#include "launcher.hpp"

#include <cmath>

namespace r3 {
namespace {
constexpr std::uint32_t kReturnGraceMs = 50;

bool at_gate(float travel, float gate, const LaunchConfig& cfg) {
    return std::abs(travel - gate) <= cfg.gate_tolerance_m;
}
} // namespace

Fault Launcher::start(const Inputs& in, std::uint16_t ready) {
    if (!in.host || m_phase != Phase::Idle) return Fault::NotReady;
    if (ready != kAllReady) return (ready & AimReady) ? Fault::NotReady : Fault::Aim;

    m_rpm = in.host->packet.launch_rpm;
    m_gate_count = in.sensors.limits.out_count;
    m_gate_rpm = {};
    m_start_ms = in.now;
    m_phase = Phase::Outward;
    m_aim.reset();
    return Fault::None;
}

Fault Launcher::periodic(const Inputs& in, const Config& cfg, Outputs& out) {
    if (m_phase == Phase::Idle) return Fault::None;
    const auto fault = check_motion(in, cfg);
    if (fault != Fault::None) return fault;

    // G1 到达后先制动再换向，G2 到达后再制动一次才算完成。
    switch (m_phase) {
    case Phase::Outward:
    case Phase::Return:
        return move(in, cfg.launch, out);
    case Phase::ReverseWait:
    case Phase::Stopping:
        return brake(in, cfg.launch, out);
    default:
        return Fault::NotReady;
    }
}

Fault Launcher::check_motion(const Inputs& in, const Config& cfg) {
    const auto& fb = in.sensors;
    const auto& limits = fb.limits;
    const auto& launch = cfg.launch;
    if (!fb.has(kLaunchPairOnline | Encoder)) return Fault::MotorOffline;
    if (!limits.gates_wired || (limits.gate_home && limits.gate_out)) return Fault::Limits;
    if (!path_clear(in, cfg)) return Fault::NotReady;

    const float min_travel = launch.home_m - launch.gate_tolerance_m;
    const float max_travel = launch.end_m + launch.gate_tolerance_m;
    if (!(fb.travel_m >= min_travel && fb.travel_m <= max_travel)) return Fault::Travel;

    const auto [a, b] = fb.launch;
    const float max_rpm = launch.max_rpm + launch.max_pair_error_rpm;
    if (!(std::abs(a - b) <= launch.max_pair_error_rpm)) return Fault::Desync;
    if (std::abs(a) > max_rpm || std::abs(b) > max_rpm) return Fault::Desync;
    return Fault::None;
}

Fault Launcher::move(const Inputs& in, const LaunchConfig& cfg, Outputs& out) {
    const bool outward = m_phase == Phase::Outward;
    const auto elapsed_ms = in.now - m_start_ms;
    const auto timeout = outward ? cfg.outward_ms : cfg.return_ms;
    if (elapsed_ms >= timeout) return Fault::Timeout;

    const auto& limits = in.sensors.limits;
    const auto travel = in.sensors.travel_m;
    const auto count = outward ? limits.out_count : limits.home_count;
    if (count != m_gate_count) {
        // 只接受目标门的一个新沿。门脉冲即使短于控制周期也能由 EXTI 计数捕捉。
        const float target = outward ? cfg.end_m : cfg.home_m;
        if (count - m_gate_count != 1 || !at_gate(travel, target, cfg)) return Fault::Travel;
        if (outward) m_gate_rpm = in.sensors.launch;
        m_phase = outward ? Phase::ReverseWait : Phase::Stopping;
        m_start_ms = in.now;
        out.brake_ma = cfg.brake_ma;
        return Fault::None;
    }

    // 没有新沿时，只有起点门允许保持有效，并且编码器仍须位于起点窗口。
    const auto [a, b] = in.sensors.launch;
    if (outward) {
        if (limits.gate_out || (limits.gate_home && !at_gate(travel, cfg.home_m, cfg))) {
            return Fault::Limits;
        }
        if (a < -kStoppedRpm || b < -kStoppedRpm) return Fault::Direction;
        out.launch_rpm = m_rpm;
    } else {
        if (limits.gate_home || (limits.gate_out && !at_gate(travel, cfg.end_m, cfg))) {
            return Fault::Limits;
        }
        if (elapsed_ms > kReturnGraceMs && (a > kStoppedRpm || b > kStoppedRpm))
            return Fault::Direction;
        out.launch_rpm = -cfg.return_rpm;
    }
    return Fault::None;
}

Fault Launcher::brake(const Inputs& in, const LaunchConfig& cfg, Outputs& out) {
    const bool reversing = m_phase == Phase::ReverseWait;
    const auto& fb = in.sensors;
    const auto elapsed_ms = in.now - m_start_ms;
    const float target = reversing ? cfg.end_m : cfg.home_m;
    if (reversing && fb.limits.gate_home) return Fault::Travel;
    if (!at_gate(fb.travel_m, target, cfg)) return Fault::Travel;
    if (elapsed_ms >= cfg.stop_timeout_ms) return Fault::Timeout;

    out.brake_ma = cfg.brake_ma;
    if (elapsed_ms < cfg.reverse_wait_ms || !stopped(fb)) return Fault::None;
    // 两台电机都必须在触门之后报告过新转速，旧的零速反馈不能放行。
    for (const auto timestamp : fb.launch_ms) {
        if (!host_comm::newer(timestamp, m_start_ms)) return Fault::None;
    }

    if (reversing) {
        m_phase = Phase::Return;
        m_start_ms = in.now;
        m_gate_count = fb.limits.home_count; // 去程离开 G2 产生的沿不计入回程
    } else {
        stop();
    }
    return Fault::None;
}

} // namespace r3
