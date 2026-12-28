#pragma once

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

namespace host_comm {

inline constexpr std::uint16_t kRxPort = 9001;
inline constexpr std::uint16_t kTxPort = 9002;
inline constexpr std::array<std::uint8_t, 4> kRemoteIp{192, 168, 10, 10};
inline constexpr std::uint32_t kCommandTimeoutMs = 150;
inline constexpr std::uint16_t kUpToDownHead = 0xA357;
inline constexpr std::uint16_t kDownToUpHead = 0x53AC;
inline constexpr std::uint8_t kVersion = 1;

// v1 的数值固定，与 host/r3_link.py 保持一致。标定上限可以比协议上限更低。
inline constexpr float kMaxLaunchRpm = 2800;
inline constexpr float kMaxRangeM = 30;

enum class Action : std::uint8_t {
    None = 0,
    Home = 1,
    Extend = 2,
    Dribble = 3,
    DoubleDribble = 4,
    Load = 5,
    Shoot = 6,
    Pass = 7,
};

enum Flag : std::uint8_t { Run = 1, TargetValid = 2, BallConfirmed = 4 };
inline constexpr std::uint8_t kKnownFlags = Run | TargetValid | BallConfirmed;

/// @brief R3 下行帧。车体系 x 前、y 左，逆时针为正。动作号独立于心跳序号。
struct UpToDownPacket {
    std::uint16_t head{kUpToDownHead};
    std::uint8_t version{kVersion};
    std::uint8_t flags{};
    std::uint32_t session{};
    std::uint32_t tx_seq{};
    std::uint32_t action_id{};
    std::uint32_t observation_id{};
    std::uint16_t age_ms{};
    Action action{};
    std::uint8_t reserved{};
    std::uint16_t hoop_mm{};
    std::uint16_t reserved2{};
    float cmd_vx{};
    float cmd_vy{};
    float cmd_wz{};
    float range_m{};
    float yaw_error_rad{};
    float launch_rpm{};

    /// @brief 自动接管和瞄准时，主机必须明确请求底盘静止。
    [[nodiscard]] constexpr bool zero_motion() const {
        return cmd_vx == 0 && cmd_vy == 0 && cmd_wz == 0;
    }
};

/// @brief R3 上行帧。转速为减速后机械 rpm，角度为 rad，行程为 m。
struct DownToUpPacket {
    std::uint16_t head{kDownToUpHead};
    std::uint8_t version{kVersion};
    std::uint8_t power{}; // 编译允许的输出组
    std::uint32_t session{};
    std::uint32_t tx_seq{};
    std::uint32_t rx_seq{};
    std::uint32_t uptime_ms{};
    std::uint32_t action_id{};
    std::uint16_t flags{};
    std::uint16_t ready{};
    std::uint8_t mode{};
    std::uint8_t phase{};
    std::uint8_t result{};
    std::uint8_t fault{};
    std::uint8_t online{};
    std::uint8_t limits{};
    std::uint8_t bounces{};
    std::uint8_t air_state{};
    std::uint16_t air_requested{};
    std::uint16_t air_actual{};
    std::uint16_t air_faults{};
    std::uint16_t air_timeout_ms{};
    std::uint32_t gate_out_count{};
    std::uint32_t gate_home_count{};
    std::array<float, 3> wheel_rpm{};
    std::array<float, 2> launch_rpm{};
    float target_rpm{};
    float travel_m{};
    float reach_rad{};
    float yaw_rad{};
    float gyro_rad_s{};
    std::array<float, 2> gate_rpm{};
};

static_assert(std::endian::native == std::endian::little && std::numeric_limits<float>::is_iec559);
static_assert(sizeof(UpToDownPacket) == 52 && offsetof(UpToDownPacket, cmd_vx) == 28);
static_assert(sizeof(DownToUpPacket) == 100 && offsetof(DownToUpPacket, wheel_rpm) == 52);

/// @brief 按 32 位序号空间判断新旧，允许自然回绕。
[[nodiscard]] constexpr bool newer(std::uint32_t a, std::uint32_t b) {
    return a != b && (a - b) < 0x80000000U;
}

/// @brief 校验协议层。设备实际行程、速度和标定范围由应用层进一步限制。
[[nodiscard]] inline bool valid(const UpToDownPacket& pkt) {
    if (pkt.head != kUpToDownHead || pkt.version != kVersion || !pkt.session) return false;
    if (pkt.reserved || pkt.reserved2 || (pkt.flags & ~kKnownFlags)) return false;
    if (pkt.action > Action::Pass || (pkt.action == Action::None) != (pkt.action_id == 0))
        return false;

    // 停机帧不能夹带动作。有效目标必须可追溯到一次有距离的观测。
    if (!(pkt.flags & Run) && (pkt.flags || pkt.action_id || !pkt.zero_motion())) return false;
    if ((pkt.flags & TargetValid) && (!pkt.observation_id || !(pkt.range_m > 0))) return false;

    // 正向检查上下界，NaN 和无穷值也会被拒绝。
    return std::abs(pkt.cmd_vx) <= 5 && std::abs(pkt.cmd_vy) <= 5 && std::abs(pkt.cmd_wz) <= 10 &&
           pkt.range_m >= 0 && pkt.range_m <= kMaxRangeM && std::abs(pkt.yaw_error_rad) <= 3.142f &&
           pkt.launch_rpm >= 0 && pkt.launch_rpm <= kMaxLaunchRpm;
}

struct Received {
    UpToDownPacket packet;
    std::uint32_t received_ms;
    std::uint32_t generation{}; // 停机或重新接入后变化，防止控制任务漏读短暂停机帧
};

/// @brief 只保存最新一帧。上电、换会话或失联后先收停机帧，重复包不能续命。
class Inbox {
public:
    /// @brief 验证来源会话和心跳顺序。过期后仍保留旧序号，防止重放。
    bool accept(const UpToDownPacket& pkt, std::uint32_t now) {
        if (!valid(pkt)) return false;

        const bool same_session = m_latest && pkt.session == m_latest->packet.session;
        const bool online = fresh(now);
        const bool reconnect = !same_session || !online;
        if (same_session && !newer(pkt.tx_seq, m_latest->packet.tx_seq)) return false;
        if (reconnect && pkt.flags != 0) return false;
        if (!same_session && online && (m_latest->packet.flags & Run)) return false;

        // 两次控制采样之间即使紧跟着收到 RUN，停机事件也会被观察到。
        if (reconnect || !(pkt.flags & Run)) ++m_generation;
        m_latest = Received{pkt, now, m_generation};
        return true;
    }

    /// @brief 返回有效指令及本地收包时间，视觉的总年龄还需叠加上位机报告的年龄。
    [[nodiscard]] std::optional<Received> latest(std::uint32_t now) const {
        if (!fresh(now)) return {};
        return m_latest;
    }

private:
    [[nodiscard]] bool fresh(std::uint32_t now) const {
        return m_latest && now - m_latest->received_ms < kCommandTimeoutMs;
    }

    std::uint32_t m_generation{};
    std::optional<Received> m_latest;
};

} // namespace host_comm
