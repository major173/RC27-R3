#pragma once

#include "air_ctrl_feedback.hpp"
#include "host_comm_protocol.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

namespace r3 {

using host_comm::Action;
using host_comm::DownToUpPacket;
using host_comm::UpToDownPacket;

// v1 遥测值在此显式编号。调整阶段顺序时不能改变已发布的编号。
enum class Mode : std::uint8_t { Safe = 0, Manual = 1, Auto = 2, Fault = 3 };
enum class Phase : std::uint8_t {
    Idle = 0,
    Retract = 1,
    Extend = 2,
    Settle = 3,
    Push = 4,
    Catch = 5,
    Gap = 6,
    Release = 7,
    Clear = 8,
    Outward = 9,
    ReverseWait = 10,
    Return = 11,
    Stopping = 12,
    AirCheck = 13,
};
enum class Result : std::uint8_t { None = 0, Running = 1, Done = 2, Rejected = 3, Aborted = 4 };
enum class Fault : std::uint8_t {
    None = 0,
    Disarmed = 1,
    LinkLost = 2,
    RcLost = 3,
    MotorOffline = 4,
    Limits = 5,
    Timeout = 6,
    Travel = 7,
    Air = 8,
    Aim = 9,
    NotReady = 10,
    Desync = 11,
    CanTx = 12,
    Disabled = 13,
    Busy = 14,
    Direction = 15,
    ControlLate = 16,
};

enum Online : std::uint8_t {
    Front = 1,
    Left = 2,
    Right = 4,
    Reach = 8,
    LaunchA = 16,
    LaunchB = 32,
    Encoder = 64,
    ImuOk = 128
};
inline constexpr std::uint8_t kWheelsOnline = Front | Left | Right;
inline constexpr std::uint8_t kLaunchPairOnline = LaunchA | LaunchB;

enum Ready : std::uint16_t {
    PairReady = 1,
    HomeReady = 2,
    ClearReady = 4,
    StillReady = 8,
    AimReady = 16,
    BallReady = 32,
    SpeedReady = 64,
    LocalReady = 128
};
inline constexpr std::uint16_t kAllReady = PairReady | HomeReady | ClearReady | StillReady |
                                           AimReady | BallReady | SpeedReady | LocalReady;

struct Twist {
    float vx{};
    float vy{};
    float wz{};
};

enum class AirTest : std::uint8_t { None, Claw, Push };

struct Remote {
    bool online{};
    bool automatic{}; // SE
    bool pause{};     // SA
    bool permit{};    // SD，松开即撤销
    Twist stick{};    // 归一化后的前、左、逆时针
    Action manual_action{};
    AirTest air_test{};

    /// @brief SB 选择机构，SC 低或高位选择动作。自动模式只保留摇杆接管。
    constexpr void read_switches(float sb, float sc, bool checkout) {
        manual_action = Action::None;
        air_test = AirTest::None;
        const bool low = sc < 0.25f;
        const bool high = sc > 0.75f;
        if (automatic || (!low && !high)) return;

        if (checkout)
            air_test = low ? AirTest::Claw : AirTest::Push;
        else if (sb < 0.25f)
            manual_action = low ? Action::Home : Action::Extend;
        else if (sb < 0.75f)
            manual_action = low ? Action::Dribble : Action::DoubleDribble;
        else if (high)
            manual_action = Action::Load;
    }

    /// @brief 归一化摇杆超出死区才申请接管。
    [[nodiscard]] bool stick_active() const {
        constexpr float kDeadband = 0.05f;
        return std::abs(stick.vx) > kDeadband || std::abs(stick.vy) > kDeadband ||
               std::abs(stick.wz) > kDeadband;
    }

    [[nodiscard]] bool neutral() const {
        return !stick_active() && manual_action == Action::None && air_test == AirTest::None;
    }
};

struct Limits {
    bool reach_wired{};
    bool gates_wired{};
    bool inner{};
    bool outer{};
    bool gate_out{};
    bool gate_home{};
    std::uint32_t out_count{};
    std::uint32_t home_count{};
};

struct Sensors {
    std::uint8_t online{};
    std::array<float, 3> wheels{};
    std::array<float, 2> launch{};
    std::array<std::uint32_t, 2> launch_ms{};
    float travel_m{};
    float reach_rad{};         // 已按收回正向换算的输出轴累计角
    float reach_motor_rad_s{}; // PID 反馈使用驱动器自身方向的输出轴速度
    float yaw{};
    float gyro{};
    Limits limits;
    air_ctrl::Feedback air;
    bool tx_failed{};

    [[nodiscard]] bool has(std::uint8_t mask) const { return (online & mask) == mask; }
};

struct Inputs {
    std::uint32_t now{};
    Remote rc;
    Sensors sensors;
    std::optional<host_comm::Received> host;
};

/// @brief 每个控制周期从全零构造，故障时丢弃本周期全部请求。
struct Outputs {
    std::array<float, 3> wheels{};
    float reach_rad_s{};
    float launch_rpm{};
    float brake_ma{};
    std::uint16_t air{};
};

} // namespace r3
