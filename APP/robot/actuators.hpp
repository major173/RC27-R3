#pragma once

#include "config_types.hpp"
#include "robot_types.hpp"

namespace r3 {

enum class Bus : std::uint8_t { Chassis = 1, Reach = 2, Launch = 4 };

/// @brief 三路 CAN 共用一次采样得到的目标。序号用于隔离迟到的发送结果。
struct MotorCmd {
    std::uint32_t seq{};
    std::uint32_t at_ms{};
    Outputs out{};
    std::array<float, 3> wheel_fb_rpm{}; // 与底盘目标同一周期，前、左、右
    float reach_fb_rad_s{};              // 同一周期的伸缩速度反馈，供 CAN2 速度环使用
};

/// @brief 每 1 ms 发布一次。跨任务访问由调用方在短临界区内完成。
class Actuators {
public:
    explicit constexpr Actuators(const Config& cfg) : m_air_mask(cfg.air_mask()) {
        if (cfg.drive_enabled) m_mask |= bit(Bus::Chassis);
        if (cfg.reach_enabled) m_mask |= bit(Bus::Reach);
        if (cfg.launch_enabled) m_mask |= bit(Bus::Launch);
    }

    [[nodiscard]] constexpr bool enabled(Bus bus) const { return m_mask & bit(bus); }

    /// @brief 新周期覆盖旧目标，所有已使能的总线都要重新报告发送结果。
    void publish(const Inputs& in, const Outputs& out) {
        m_cmd = {m_cmd.seq + 1, in.now, out, in.sensors.wheels, in.sensors.reach_motor_rad_s};
        m_pending = m_mask;
        m_failed = false;
    }

    /// @brief 每条总线每周期只消费一次，错过本周期时只允许发送零目标。
    [[nodiscard]] MotorCmd read(Bus bus, std::uint32_t now) const {
        if (now == m_cmd.at_ms && (m_pending & bit(bus))) return m_cmd;
        return {.seq = m_cmd.seq, .at_ms = m_cmd.at_ms};
    }

    /// @brief 这里的成功仅指 CAN 控制器接受了报文，电机在线另由反馈判定。
    void finish(Bus bus, std::uint32_t seq, std::uint32_t now, bool ok) {
        if (seq != m_cmd.seq || !(m_pending & bit(bus))) return;
        m_pending = static_cast<std::uint8_t>(m_pending & ~bit(bus));
        if (!ok || now != m_cmd.at_ms) m_failed = true;
    }

    /// @brief 控制任务在下一周期采样前核验，漏发和发送失败都进入 CanTx 保护。
    [[nodiscard]] bool tx_ok() const { return !m_failed && m_pending == 0; }

    /// @brief 全部已启用总线提交成功后才能请求气路。控制任务停更时全关。
    [[nodiscard]] std::uint16_t air(std::uint32_t now) const {
        constexpr std::uint32_t kTimeoutMs = 10;
        if (!tx_ok() || now - m_cmd.at_ms >= kTimeoutMs) return 0;
        return m_cmd.out.air & m_air_mask;
    }

private:
    static constexpr std::uint8_t bit(Bus bus) { return static_cast<std::uint8_t>(bus); }

    MotorCmd m_cmd{};
    std::uint16_t m_air_mask{};
    std::uint8_t m_mask{};
    std::uint8_t m_pending{};
    bool m_failed{};
};

} // namespace r3
