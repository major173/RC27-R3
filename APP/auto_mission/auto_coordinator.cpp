#include "auto_coordinator.hpp"

namespace auto_mission {
using namespace r3;

namespace {
constexpr std::uint32_t kMaxCycleGapMs = 10;
} // namespace

Outputs AutoCoordinator::periodic(const Inputs& in) {
    const bool late = m_last_ms && in.now - *m_last_ms > kMaxCycleGapMs;
    m_last_ms = in.now;

    // 停机优先于故障锁存。重新授权前，必须在遥控在线、未暂停时松开 SD 并回中。
    const auto& rc = in.rc;
    const bool host_stop =
        rc.automatic && !m_override && in.host && !(in.host->packet.flags & host_comm::Run);
    if (!rc.online || rc.pause || !rc.permit || host_stop) {
        stop(rc.online ? Fault::Disarmed : Fault::RcLost, Mode::Safe);
        m_released = rc.online && !rc.pause && !rc.permit && rc.neutral();
        return {};
    }
    if (m_mode == Mode::Fault) return {};

    Outputs out{};
    auto fault = authorize(in);
    if (late) fault = Fault::ControlLate;
    if (fault == Fault::None) fault = execute(in, out);
    if (fault == Fault::None) return out;

    stop(fault, Mode::Fault);
    return {};
}

Phase AutoCoordinator::phase() const {
    if (m_checkout.active()) return Phase::AirCheck;
    if (m_handler.phase() != Phase::Idle) return m_handler.phase();
    return m_launcher.phase();
}

void AutoCoordinator::stop(Fault reason, Mode next) {
    if (phase() != Phase::Idle) m_result = Result::Aborted;
    m_checkout = {};
    m_handler.stop();
    m_launcher.stop();
    m_mode = next;
    m_fault = reason;
    m_override = false;
    m_released = false;
    m_ready = 0;
}

Fault AutoCoordinator::authorize(const Inputs& in) {
    const auto& rc = in.rc;
    const bool entering = m_mode == Mode::Safe;
    if (entering) {
        if (!m_released || !rc.neutral()) return Fault::Disarmed;
        m_auto_switch = rc.automatic;
        m_mode = rc.automatic ? Mode::Auto : Mode::Manual;
        m_last_manual = Action::None;
        m_fault = Fault::None;
    }
    if (rc.automatic != m_auto_switch) return Fault::Disarmed;
    if (m_mode != Mode::Auto) return Fault::None;

    // 只有纯行驶允许直接接管。机构运动中拨杆将中止动作并锁存故障。
    if (rc.stick_active()) {
        if (phase() != Phase::Idle) return Fault::Disarmed;
        stop(Fault::Disarmed, Mode::Manual);
        m_override = true;
        return Fault::None;
    }
    if (!in.host || !(in.host->packet.flags & host_comm::Run)) return Fault::LinkLost;

    const auto& host = *in.host;
    const auto& pkt = host.packet;
    if (!entering) {
        if (pkt.session != m_session || host.generation != m_generation) return Fault::LinkLost;
        return Fault::None;
    }

    if (pkt.action != Action::None || !pkt.zero_motion()) return Fault::Disarmed;
    if (pkt.session != m_session) {
        m_session = pkt.session;
        m_action_id = 0;
        m_result = Result::None;
    }
    m_generation = host.generation;
    return Fault::None;
}

std::expected<AutoCoordinator::Command, Fault> AutoCoordinator::select_command(const Inputs& in) {
    if (m_mode == Mode::Auto) {
        const auto& pkt = in.host->packet; // authorize 已验证本次采样
        if (!pkt.action_id) {
            return Command{.velocity = {pkt.cmd_vx, pkt.cmd_vy, pkt.cmd_wz}};
        }
        if (m_action_id && !host_comm::newer(pkt.action_id, m_action_id)) return Command{};
        if (phase() != Phase::Idle) return std::unexpected(Fault::Busy);

        // 先消费动作号，避免准入条件恢复后，重发的旧动作突然执行。
        m_action_id = pkt.action_id;
        return Command{.action = pkt.action};
    }

    const auto& rc = in.rc;
    Command cmd{};
    if (!m_override && m_last_manual == Action::None) cmd.action = rc.manual_action;
    m_last_manual = rc.manual_action;
    if (!rc.stick_active()) return cmd;
    if (phase() != Phase::Idle || cmd.action != Action::None) return std::unexpected(Fault::Busy);

    cmd.velocity = m_chassis.manual(rc.stick);
    return cmd;
}

Fault AutoCoordinator::dispatch(const Inputs& in, Action action) {
    if (phase() != Phase::Idle) return Fault::Busy;
    if (action == Action::Shoot || action == Action::Pass) {
        if (m_mode != Mode::Auto || !m_cfg.launch_enabled) return Fault::Disabled;
        return m_launcher.start(in, m_ready);
    }
    return m_handler.start(action, in, m_cfg);
}

Fault AutoCoordinator::execute(const Inputs& in, Outputs& out) {
    const auto& fb = in.sensors;
    if (fb.tx_failed) return Fault::CanTx;
    if (m_cfg.air_checkout) {
        if (in.rc.automatic || in.rc.stick_active()) return Fault::Disarmed;
        return m_checkout.periodic(in, m_cfg.air, out);
    }
    if (m_cfg.drive_enabled && !fb.has(kWheelsOnline)) return Fault::MotorOffline;

    const bool idle = phase() == Phase::Idle;
    const auto mask = m_cfg.air.mask();
    if (m_cfg.air_enabled && idle && fb.air.ready(in.now, mask) && (fb.air.actual & mask)) {
        return Fault::Air;
    }

    m_ready = m_launcher.readiness(in, m_cfg, idle && m_mode == Mode::Auto);
    const auto cmd = select_command(in);
    if (!cmd) return cmd.error();

    // 准入失败只回报拒绝。已开始的动作发生故障才中止并锁存。
    if (cmd->action != Action::None) {
        m_fault = dispatch(in, cmd->action);
        if (m_fault != Fault::None) {
            m_result = Result::Rejected;
            return Fault::None;
        }
        m_result = Result::Running;
    }

    // 新动作在本周期立即生效。直至机构完成，底盘目标始终为零。
    if (phase() == Phase::Idle) {
        if (m_cfg.drive_enabled) out.wheels = m_chassis.periodic(cmd->velocity);
        return Fault::None;
    }
    Fault fault;
    if (m_launcher.phase() != Phase::Idle) {
        fault = m_launcher.periodic(in, m_cfg, out);
    } else {
        fault = m_handler.periodic(in, m_cfg, out);
    }
    if (fault == Fault::None && phase() == Phase::Idle) m_result = Result::Done;
    return fault;
}

} // namespace auto_mission
