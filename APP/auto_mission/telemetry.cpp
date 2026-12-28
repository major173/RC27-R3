#include "auto_coordinator.hpp"

namespace auto_mission {
using namespace r3;

namespace {

// 顺序与 docs/protocol.md 的上行帧位表一致。位编码只在遥测出口进行。
std::uint16_t status_flags(const Inputs& in, const Config& cfg, bool takeover) {
    const auto& rc = in.rc;
    std::uint16_t flags = 0;
    if (rc.online) flags |= 1U << 0;
    if (rc.automatic) flags |= 1U << 1;
    if (rc.pause) flags |= 1U << 2;
    if (rc.permit) flags |= 1U << 3;
    if (takeover) flags |= 1U << 4;
    if (in.host) flags |= 1U << 5;
    if (in.sensors.air.ready(in.now, cfg.air.mask())) flags |= 1U << 6;
    if (cfg.fixed_rig) flags |= 1U << 7;
    if (cfg.air_checkout) flags |= 1U << 8;
    return flags;
}

std::uint8_t limit_flags(const Limits& limits) {
    std::uint8_t flags = 0;
    if (limits.inner) flags |= 1U << 0;
    if (limits.outer) flags |= 1U << 1;
    if (limits.gate_out) flags |= 1U << 2;
    if (limits.gate_home) flags |= 1U << 3;
    if (limits.reach_wired) flags |= 1U << 4;
    if (limits.gates_wired) flags |= 1U << 5;
    return flags;
}

} // namespace

DownToUpPacket AutoCoordinator::telemetry(const Inputs& in, const Outputs& out) const {
    const auto& fb = in.sensors;
    const auto& air = fb.air;
    const auto session = in.host ? in.host->packet.session : 0;

    // tx_seq 由网络任务发送时填写。切换会话后不可回显上一会话的动作号。
    return {
        .power = m_cfg.power_mask(),
        .session = session,
        .rx_seq = in.host ? in.host->packet.tx_seq : 0,
        .uptime_ms = in.now,
        .action_id = session == m_session ? m_action_id : 0,
        .flags = status_flags(in, m_cfg, m_override),
        .ready = m_ready,
        .mode = static_cast<std::uint8_t>(m_mode),
        .phase = static_cast<std::uint8_t>(phase()),
        .result = static_cast<std::uint8_t>(m_result),
        .fault = static_cast<std::uint8_t>(m_fault),
        .online = fb.online,
        .limits = limit_flags(fb.limits),
        .bounces = m_handler.bounces(),
        .air_state = air.state,
        .air_requested = out.air,
        .air_actual = air.actual,
        .air_faults = air.faults,
        .air_timeout_ms = air.timeout_ms,
        .gate_out_count = fb.limits.out_count,
        .gate_home_count = fb.limits.home_count,
        .wheel_rpm = fb.wheels,
        .launch_rpm = fb.launch,
        .target_rpm = out.launch_rpm,
        .travel_m = fb.travel_m,
        .reach_rad = fb.reach_rad,
        .yaw_rad = fb.yaw,
        .gyro_rad_s = fb.gyro,
        .gate_rpm = m_launcher.gate_rpm(),
    };
}

} // namespace auto_mission
