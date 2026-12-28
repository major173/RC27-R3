#include "launcher.hpp"

#include <algorithm>
#include <cmath>

namespace r3 {
namespace {
constexpr std::uint32_t kMaxAgeMs = 80;
constexpr std::uint32_t kStableMs = 60;
constexpr std::uint8_t kMinFrames = 3;
constexpr float kYawErrorRad = 0.01745f;
constexpr float kMaxRangeChangeM = 0.05f;
constexpr float kMaxGyroRadS = 0.04f;
constexpr float kMaxWheelRpm = 2;

bool stationary(const Sensors& fb) {
    if (!fb.has(kWheelsOnline | ImuOk)) return false;
    return std::abs(fb.gyro) <= kMaxGyroRadS &&
           std::ranges::all_of(fb.wheels, [](float rpm) { return std::abs(rpm) <= kMaxWheelRpm; });
}

bool fresh_observation(const host_comm::Received& host, std::uint32_t now) {
    const auto& pkt = host.packet;
    if (!(pkt.flags & host_comm::TargetValid) || !pkt.observation_id) return false;
    const auto age_ms = now - host.received_ms;
    return age_ms <= kMaxAgeMs && pkt.age_ms <= kMaxAgeMs - age_ms;
}
} // namespace

bool AimWindow::update(const host_comm::Received& host, std::uint32_t now, bool aligned) {
    const auto& pkt = host.packet;
    if (m_session != pkt.session) {
        reset();
        m_session = pkt.session;
    }

    // 无效的新帧也占用观测号，重发它不能补计为新的有效帧。
    const bool fresh = !m_obs_id || host_comm::newer(pkt.observation_id, m_obs_id);
    if (fresh && pkt.observation_id) m_obs_id = pkt.observation_id;
    if (!aligned || pkt.observation_id != m_obs_id || !fresh_observation(host, now)) {
        m_frames = 0;
        return false;
    }

    // 比较窗口首帧的距离，避免每帧小幅偏移造成累计漂移。
    if (now - m_last_ms > kMaxAgeMs || std::abs(pkt.range_m - m_range_m) > kMaxRangeChangeM) {
        m_frames = 0;
    }
    if (fresh) {
        const auto captured_ms = host.received_ms - pkt.age_ms;
        if (m_frames && !host_comm::newer(captured_ms, m_last_ms)) {
            m_frames = 0;
            return false;
        }
        if (!m_frames) {
            m_first_ms = captured_ms;
            m_range_m = pkt.range_m;
        }
        m_last_ms = captured_ms;
        if (m_frames < kMinFrames) ++m_frames;
    }
    return m_frames >= kMinFrames && m_last_ms - m_first_ms >= kStableMs;
}

bool Launcher::stopped(const Sensors& fb) {
    const auto [a, b] = fb.launch;
    return std::abs(a) <= kStoppedRpm && std::abs(b) <= kStoppedRpm;
}

bool Launcher::path_clear(const Inputs& in, const Config& cfg) {
    if (cfg.fixed_rig) return true;
    const auto& limits = in.sensors.limits;
    if (!limits.reach_wired || limits.inner || !limits.outer) return false;
    if (!cfg.air_enabled) return true;

    const auto mask = cfg.air.mask();
    const auto& air = in.sensors.air;
    return air.ready(in.now, mask) && !(air.actual & mask);
}

std::uint16_t Launcher::readiness(const Inputs& in, const Config& cfg, bool permitted) {
    const auto& fb = in.sensors;
    const auto& limits = fb.limits;
    const auto& launch = cfg.launch;
    const bool at_home = std::abs(fb.travel_m - launch.home_m) <= launch.gate_tolerance_m;
    std::uint16_t bits = 0;
    if (fb.has(kLaunchPairOnline) && stopped(fb)) bits |= PairReady;
    if (fb.has(Encoder) && limits.gates_wired && limits.gate_home && !limits.gate_out && at_home) {
        bits |= HomeReady;
    }
    if (path_clear(in, cfg)) bits |= ClearReady;
    if (permitted && cfg.launch_enabled && m_phase == Phase::Idle) bits |= LocalReady;

    if (!in.host) {
        m_aim.reset();
        return bits;
    }
    const auto& pkt = in.host->packet;
    const bool still = pkt.zero_motion() && (cfg.fixed_rig || stationary(fb));
    const bool in_range = pkt.range_m >= launch.min_range_m && pkt.range_m <= launch.max_range_m;
    const bool aligned = still && in_range && std::abs(pkt.yaw_error_rad) <= kYawErrorRad;
    const auto height = pkt.action == Action::Pass ? 0 : launch.hoop_mm;
    const bool speed_ok = pkt.launch_rpm > 0 && pkt.launch_rpm <= launch.max_rpm;

    if (still) bits |= StillReady;
    if (pkt.flags & host_comm::BallConfirmed) bits |= BallReady;
    if (speed_ok && in_range && pkt.hoop_mm == height) bits |= SpeedReady;
    if (cfg.fixed_rig || m_aim.update(*in.host, in.now, aligned)) bits |= AimReady;
    return bits;
}

} // namespace r3
