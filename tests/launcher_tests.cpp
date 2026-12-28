#include "test_support.hpp"

namespace test {
namespace {

void single_shot() {
    Rig r;
    r.shoot();
    r.packet().launch_rpm = 950;
    r.tick(100);
    CHECK(r.out.launch_rpm == 800);
    r.arrive();
    auto& s = r.in.sensors;
    s.limits.gate_out = false;
    s.limits.gate_home = true;
    s.travel_m = r.config.launch.home_m;
    ++s.limits.home_count;
    r.tick();
    CHECK(r.phase() == Phase::Stopping && r.out.launch_rpm == 0);
    r.tick(r.config.launch.reverse_wait_ms);
    CHECK(r.phase() == Phase::Idle && r.result() == Result::Done);
    r.tick(300);
    r.check_off();
    CHECK(r.t.action_id == 1 && r.result() == Result::Done);
    r.request(Action::Shoot, 2);
    CHECK(r.out.launch_rpm == 950 && r.t.action_id == 2);
    r.in.rc.pause = true;
    r.tick();
    CHECK(r.result() == Result::Aborted);
    r.check_off();
}

void reject_stale_aim() {
    Rig r;
    r.update_vision = false;
    r.arm();
    r.request(Action::Shoot);
    CHECK(r.result() == Result::Rejected && r.fault() == Fault::Aim);
    r.update_vision = true;
    r.tick(500);
    CHECK(r.t.ready == kAllReady);
    r.check_off();
    r.request(Action::Shoot, 2);
    CHECK(r.phase() == Phase::Outward);
}

using Disturbance = void (*)(Rig&);

// 在 CHECK 里传入故障条件，报错可直接定位具体的扰动与预期结果。
bool rejected(Ready missing, Disturbance disturb) {
    Rig rig;
    rig.arm();
    disturb(rig);
    rig.request(Action::Shoot);
    rig.check_off();
    return rig.result() == Result::Rejected && !(rig.t.ready & missing);
}

bool aborted(Fault expected, Disturbance disturb) {
    Rig rig;
    rig.shoot();
    disturb(rig);
    rig.tick();
    rig.check_off();
    return rig.mode() == Mode::Fault && rig.result() == Result::Aborted && rig.fault() == expected;
}

void preflight_checks() {
    CHECK(rejected(AimReady, [](Rig& r) { r.packet().age_ms = 81; }));
    CHECK(rejected(AimReady, [](Rig& r) { r.packet().yaw_error_rad = -0.1f; }));
    CHECK(rejected(SpeedReady, [](Rig& r) { r.packet().hoop_mm = 3050; }));
    CHECK(rejected(BallReady, [](Rig& r) { r.packet().flags &= ~host_comm::BallConfirmed; }));
    CHECK(rejected(StillReady, [](Rig& r) { r.in.sensors.gyro = 0.3f; }));
    CHECK(rejected(ClearReady, [](Rig& r) { r.in.sensors.limits.outer = false; }));
    CHECK(rejected(StillReady, [](Rig& r) { r.in.sensors.wheels[1] = -100; }));
    CHECK(rejected(HomeReady, [](Rig& r) { r.in.sensors.limits.gate_home = false; }));
    CHECK(rejected(SpeedReady, [](Rig& r) { r.packet().launch_rpm = 1001; }));
    CHECK(rejected(PairReady, [](Rig& r) { r.in.sensors.launch = {6, 6}; }));
    CHECK(rejected(HomeReady, [](Rig& r) { r.in.sensors.limits.gates_wired = false; }));
    CHECK(rejected(LocalReady, [](Rig& r) { r.config.launch_enabled = false; }));
}

void motion_checks() {
    CHECK(aborted(Fault::LinkLost, [](Rig& r) { r.in.host.reset(); }));
    CHECK(aborted(Fault::MotorOffline, [](Rig& r) { r.in.sensors.online &= ~Encoder; }));
    CHECK(aborted(Fault::MotorOffline, [](Rig& r) { r.in.sensors.online &= ~LaunchB; }));
    CHECK(aborted(Fault::Desync, [](Rig& r) { r.in.sensors.launch = {500, 200}; }));
    CHECK(aborted(Fault::NotReady, [](Rig& r) { r.in.sensors.limits.outer = false; }));
    CHECK(aborted(Fault::Travel, [](Rig& r) { ++r.in.sensors.limits.out_count; }));
    CHECK(aborted(Fault::Travel, [](Rig& r) { r.in.sensors.travel_m = 0.9f; }));
    CHECK(aborted(Fault::Timeout, [](Rig& r) { r.tick(r.config.launch.outward_ms); }));
    CHECK(aborted(Fault::Timeout, [](Rig& r) {
        r.arrive();
        r.tick(r.config.launch.return_ms);
    }));
    CHECK(aborted(Fault::CanTx, [](Rig& r) { r.in.sensors.tx_failed = true; }));
    CHECK(aborted(Fault::LinkLost, [](Rig& r) { ++r.in.host->generation; }));
    CHECK(aborted(Fault::ControlLate, [](Rig& r) { r.in.now += 12; }));
    CHECK(aborted(Fault::Busy, [](Rig& r) { r.request(Action::Load, 2); }));
    CHECK(aborted(Fault::Direction, [](Rig& r) { r.in.sensors.launch = {-6, -6}; }));
    CHECK(aborted(Fault::Direction, [](Rig& r) {
        r.arrive();
        r.in.sensors.launch = {6, 6};
        r.tick(49);
        CHECK(r.phase() == Phase::Return);
    }));
    CHECK(aborted(Fault::Travel, [](Rig& r) {
        r.in.sensors.limits.gate_home = false;
        r.in.sensors.travel_m = r.config.launch.end_m;
        r.in.sensors.limits.out_count += 2;
    }));
}

void gate_edges_and_stale_motor() {
    Rig rig;
    auto& sensors = rig.in.sensors;
    sensors.limits.out_count = 0xFFFFFFFFU;
    rig.shoot();

    // 极短的 G1 脉冲已消失，但中断计数从 UINT32_MAX 回绕到 0。
    sensors.limits.gate_home = false;
    ++sensors.limits.out_count;
    sensors.travel_m = rig.config.launch.end_m;
    rig.tick();
    CHECK(rig.phase() == Phase::ReverseWait && rig.out.brake_ma == rig.config.launch.brake_ma);

    // 一台电机在触门同毫秒报告零速，另一台正常刷新，仍不能放行。
    rig.update_motors = false;
    sensors.launch_ms[0] = rig.in.now + 1;
    rig.tick(rig.config.launch.reverse_wait_ms);
    CHECK(rig.phase() == Phase::ReverseWait && rig.out.launch_rpm == 0);
    sensors.launch_ms[1] = rig.in.now;
    rig.tick();
    CHECK(rig.phase() == Phase::Return && rig.out.launch_rpm == 0);
    CHECK(rig.out.brake_ma == rig.config.launch.brake_ma);
    rig.tick();
    CHECK(rig.out.launch_rpm == -rig.config.launch.return_rpm && rig.out.brake_ma == 0);
}

void observation_window() {
    Rig rig;
    auto& packet = rig.packet();
    rig.update_vision = false;
    rig.in.rc.permit = false;
    rig.tick();
    rig.in.rc.permit = true;
    rig.tick();
    // 每毫秒有新心跳，独立观测只有三帧，时间跨度还差 1 ms。
    rig.tick(29);
    ++packet.observation_id;
    rig.tick();
    rig.tick(28);
    ++packet.observation_id;
    rig.tick();
    CHECK(!(rig.t.ready & AimReady));
    rig.tick();
    CHECK(!(rig.t.ready & AimReady));
    ++packet.observation_id;
    rig.tick();
    CHECK(rig.t.ready & AimReady);

    // 更新观测号但时间倒退，不能延续稳定窗口。
    packet.age_ms = 2;
    ++packet.observation_id;
    rig.tick();
    CHECK(!(rig.t.ready & AimReady));
}

} // namespace

void launcher_tests() {
    single_shot();
    reject_stale_aim();
    preflight_checks();
    motion_checks();
    gate_edges_and_stale_motor();
    observation_window();
}

} // namespace test
