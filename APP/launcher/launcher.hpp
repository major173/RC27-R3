#pragma once

#include "config_types.hpp"
#include "robot_types.hpp"

namespace r3 {

/// @brief 以图像采集时刻统计连续观测。同一帧的多个心跳只能计一次。
class AimWindow {
public:
    /// @brief aligned 表示车身静止且距离和角度合格。重复心跳不能增加帧数。
    [[nodiscard]] bool update(const host_comm::Received& host, std::uint32_t now, bool aligned);
    void reset() { *this = {}; }

private:
    std::uint32_t m_session{};
    std::uint32_t m_obs_id{};
    std::uint32_t m_first_ms{};
    std::uint32_t m_last_ms{};
    float m_range_m{};
    std::uint8_t m_frames{};
};

/// @brief 双电机单次往返。触发后冻结目标，光电门与编码器共同约束换向。
class Launcher {
public:
    /// @brief 每周期更新一次瞄准窗口，返回遥测 ready 的八项准入条件。
    [[nodiscard]] std::uint16_t readiness(const Inputs& in, const Config& cfg, bool permitted);

    /// @brief 只在全部条件满足时锁存转速和 G1 计数。
    Fault start(const Inputs& in, std::uint16_t ready);

    /// @brief 推进一次去程、制动、回程或停稳。调用方须丢弃故障周期的全部输出。
    Fault periodic(const Inputs& in, const Config& cfg, Outputs& out);

    [[nodiscard]] Phase phase() const { return m_phase; }
    [[nodiscard]] const std::array<float, 2>& gate_rpm() const { return m_gate_rpm; }

    void stop() {
        m_phase = Phase::Idle;
        m_aim.reset();
    }

private:
    static constexpr float kStoppedRpm = 5;
    static bool stopped(const Sensors& fb);
    static bool path_clear(const Inputs& in, const Config& cfg);
    static Fault check_motion(const Inputs& in, const Config& cfg);
    Fault move(const Inputs& in, const LaunchConfig& cfg, Outputs& out);
    Fault brake(const Inputs& in, const LaunchConfig& cfg, Outputs& out);

    AimWindow m_aim;
    Phase m_phase{Phase::Idle};
    float m_rpm{};
    std::uint32_t m_start_ms{};
    std::uint32_t m_gate_count{};
    std::array<float, 2> m_gate_rpm{};
};

} // namespace r3
