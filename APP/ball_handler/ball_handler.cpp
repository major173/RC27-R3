#include "ball_handler.hpp"

#include <cmath>

namespace r3 {
namespace {
constexpr std::uint32_t kSettleMs = 200;
constexpr std::uint32_t kLeaveLimitMs = 300;
constexpr float kReverseToleranceRad = 0.05f;

std::uint16_t air_request(Phase phase, const AirMap& air) {
    const bool push = phase == Phase::Push;
    const bool open =
        push || phase == Phase::Catch || phase == Phase::Release || phase == Phase::Clear;
    return air.demand(open, push);
}
} // namespace

bool BallHandler::uses_air() const {
    return m_action != Action::Home && m_action != Action::Extend;
}

void BallHandler::enter(Phase phase, const Inputs& in) {
    m_phase = phase;
    m_start_ms = in.now;
    m_start_rad = in.sensors.reach_rad;
    m_limit_ms.reset();
    m_ack_ms.reset();
}

Fault BallHandler::check(const Inputs& in, const Config& cfg) const {
    const auto& fb = in.sensors;
    const auto& limits = fb.limits;
    if (!cfg.reach_enabled) return Fault::Disabled;
    if (!fb.has(Reach) || !std::isfinite(fb.reach_rad)) return Fault::MotorOffline;
    if (!limits.reach_wired || (limits.inner && limits.outer)) return Fault::Limits;
    if (uses_air() && (!cfg.air_enabled || !fb.air.ready(in.now, cfg.air.mask()))) {
        return Fault::Air;
    }
    return Fault::None;
}

Fault BallHandler::start(Action action, const Inputs& in, const Config& cfg) {
    if (m_phase != Phase::Idle) return Fault::Busy;
    if (action < Action::Home || action > Action::Load) return Fault::Disabled;
    m_action = action;
    const auto fault = check(in, cfg);
    if (fault != Fault::None) return fault;

    if (action == Action::Dribble || action == Action::DoubleDribble) m_bounces = 0;
    const bool retract = action == Action::Home || action == Action::Load;
    enter(retract ? Phase::Retract : Phase::Extend, in);
    return Fault::None;
}

Fault BallHandler::periodic(const Inputs& in, const Config& cfg, Outputs& out) {
    if (m_phase == Phase::Idle) return Fault::None;
    const auto fault = check(in, cfg);
    if (fault != Fault::None) return fault;

    if (!uses_air()) return move(in, cfg.reach, out);

    // 每阶段先核对新的电平回报，再计时或移动。回报不能证明气缸已经到位。
    const auto& air = in.sensors.air;
    out.air = air_request(m_phase, cfg.air);
    const auto elapsed_ms = in.now - m_start_ms;
    const bool updated = in.now - air.status_ms <= elapsed_ms;
    const bool matches = (air.actual & cfg.air.mask()) == out.air;
    if (!updated || !matches) {
        if (m_ack_ms || elapsed_ms >= kAirAckMs) return Fault::Air;
        return Fault::None;
    }
    if (!m_ack_ms) m_ack_ms = in.now;

    if (m_phase == Phase::Retract || m_phase == Phase::Extend || m_phase == Phase::Clear) {
        return move(in, cfg.reach, out);
    }
    return hold(in, cfg.reach, in.now - *m_ack_ms);
}

Fault BallHandler::move(const Inputs& in, const ReachConfig& reach, Outputs& out) {
    const bool retract = m_phase == Phase::Retract;
    const auto& limits = in.sensors.limits;
    const auto elapsed_ms = in.now - m_start_ms;
    const float direction = retract ? 1.0f : -1.0f;
    const float travel = (in.sensors.reach_rad - m_start_rad) * direction;
    if (elapsed_ms >= reach.timeout_ms) return Fault::Timeout;
    if (travel > reach.travel_limit_rad) return Fault::Travel;
    if (travel < -kReverseToleranceRad) return Fault::Direction;

    const bool arrived = retract ? limits.inner : limits.outer;
    const bool at_start = retract ? limits.outer : limits.inner;
    if (!arrived) {
        if (m_limit_ms) return Fault::Limits; // 首次触发后抖动，禁止自动再撞向端点
        if (elapsed_ms > kLeaveLimitMs && at_start) return Fault::Limits;
        out.reach_rad_s = direction * reach.speed_rad_s;
        return Fault::None;
    }

    // 首次触发就停止输出，持续到位后再推进。
    if (!m_limit_ms) m_limit_ms = in.now;
    if (in.now - *m_limit_ms < kLimitDebounceMs) return Fault::None;

    if (!uses_air())
        stop();
    else if (m_phase == Phase::Clear)
        enter(Phase::Gap, in);
    else
        enter(Phase::Settle, in);
    return Fault::None;
}

Fault BallHandler::hold(const Inputs& in, const ReachConfig& reach, std::uint32_t elapsed_ms) {
    // 装球在内限位松爪，完成让位后与拍球一样在外限位收尾。
    const bool loading = m_action == Action::Load;
    const bool need_inner = loading && (m_phase == Phase::Settle || m_phase == Phase::Release);
    const auto& limits = in.sensors.limits;
    if (need_inner ? !limits.inner : !limits.outer) return Fault::Limits;

    switch (m_phase) {
    case Phase::Settle:
        if (elapsed_ms >= kSettleMs) enter(loading ? Phase::Release : Phase::Push, in);
        break;
    case Phase::Release:
        if (elapsed_ms >= kSettleMs) enter(Phase::Clear, in);
        break;
    case Phase::Push:
        if (elapsed_ms >= reach.push_ms) enter(Phase::Catch, in);
        break;
    case Phase::Catch:
        if (elapsed_ms >= reach.catch_ms) {
            ++m_bounces;
            enter(Phase::Gap, in);
        }
        break;
    case Phase::Gap:
        if (m_action != Action::DoubleDribble || m_bounces >= 2)
            stop();
        else if (elapsed_ms >= reach.gap_ms)
            enter(Phase::Push, in);
        break;
    default:
        return Fault::NotReady;
    }
    return Fault::None;
}

} // namespace r3
