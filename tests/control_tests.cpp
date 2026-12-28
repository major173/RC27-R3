#include "omni_chassis.hpp"
#include "test_support.hpp"

#include <cmath>
#include <numbers>
#include <string_view>

void protocol_tests();

namespace test {

void chassis() {
    auto cfg = kSim.drive;
    OmniChassis chassis{cfg};
    const auto vx = chassis.periodic({1, 0, 0});
    CHECK(vx[0] == 0 && vx[1] < 0 && vx[2] == -vx[1]);
    const auto vy = chassis.periodic({0, 1, 0});
    CHECK(vy[0] > 0 && vy[1] == vy[2] && vy[1] == -0.5f * vy[0]);
    const auto turn = chassis.periodic({0, 0, 1});
    CHECK(turn[0] > 0 && turn[0] == turn[1] && turn[0] == turn[2]);
    cfg.max_wheel_rpm = 3;
    const auto limited = chassis.periodic({0, 1, 0});
    CHECK(std::abs(limited[0] - 3) < 1e-5f && limited[1] == -0.5f * limited[0]);
}

void wheel_drive() {
    auto cfg = kSim.drive;
    CHECK(cfg.valid(true));
    CHECK(!DriveConfig{}.valid(true));
    CHECK(DriveConfig{}.valid(false));

    // 原装减速箱转子 3591 rpm 时，轮端为 187 rpm；左右安装方向独立。
    cfg.sign = {1, -1, 1};
    constexpr float rotor_rad_s = 3591.0f * std::numbers::pi_v<float> / 30.0f;
    const float wheel_rad_s = rotor_rad_s / cfg.reduction;
    CHECK(std::abs(cfg.wheel_rpm(0, wheel_rad_s) - 187) < 0.001f);
    CHECK(std::abs(cfg.wheel_rpm(1, wheel_rad_s) + 187) < 0.001f);
    CHECK(std::abs(cfg.motor_rad_s(1, 187) + wheel_rad_s) < 0.001f);
    CHECK(std::abs(cfg.motor_rad_s(2, 187) - wheel_rad_s) < 0.001f);

    cfg.current_limit_ma = 20'000;
    CHECK(cfg.valid(true));
    cfg.current_limit_ma = 20'001;
    CHECK(!cfg.valid(true));
    cfg.current_limit_ma = 0;
    CHECK(!cfg.valid(true));
    cfg = kSim.drive;
    cfg.ki = 0;
    CHECK(cfg.valid(true));
    cfg.kp = 0;
    CHECK(!cfg.valid(true));
    cfg = kSim.drive;
    cfg.ki = -1;
    CHECK(!cfg.valid(true));
    cfg = kSim.drive;
    cfg.reduction = 0;
    CHECK(!cfg.valid(false));

    for (auto flag : {Front, Left, Right}) {
        Rig r;
        r.arm();
        r.packet().cmd_vx = 0.2f;
        r.tick();
        CHECK(r.out.wheels[1] < 0 && r.out.wheels[2] > 0);
        r.in.sensors.online &= static_cast<std::uint8_t>(~flag);
        r.tick();
        CHECK(r.fault() == Fault::MotorOffline);
        r.check_off();
    }
}

void remote_controls() {
    Remote rc;
    rc.read_switches(0, 0, false);
    CHECK(rc.manual_action == Action::Home);
    rc.read_switches(0, 1, false);
    CHECK(rc.manual_action == Action::Extend);
    rc.read_switches(0.25f, 0, false);
    CHECK(rc.manual_action == Action::Dribble);
    rc.read_switches(0.5f, 1, false);
    CHECK(rc.manual_action == Action::DoubleDribble);
    rc.read_switches(0.75f, 1, false);
    CHECK(rc.manual_action == Action::Load);
    rc.read_switches(1, 0, false);
    CHECK(rc.neutral());

    for (float sb : {0.0f, 0.5f, 1.0f}) {
        for (float sc : {0.25f, 0.5f, 0.75f}) {
            rc.read_switches(sb, sc, false);
            CHECK(rc.neutral());
            rc.read_switches(sb, sc, true);
            CHECK(rc.neutral());
        }
        rc.read_switches(sb, 0, true);
        CHECK(rc.manual_action == Action::None && rc.air_test == AirTest::Claw);
        rc.read_switches(sb, 1, true);
        CHECK(rc.manual_action == Action::None && rc.air_test == AirTest::Push);

        rc.automatic = true;
        for (float sc : {0.0f, 1.0f}) {
            rc.read_switches(sb, sc, false);
            CHECK(rc.neutral());
            rc.read_switches(sb, sc, true);
            CHECK(rc.neutral());
        }
        rc.automatic = false;
    }
    rc.stick.vx = 0.05f;
    CHECK(rc.neutral());
    rc.stick.vx = -0.051f;
    CHECK(rc.stick_active() && !rc.neutral());
}

void arbitration() {
    Rig r;
    r.in.rc.permit = true;
    r.tick();
    CHECK(r.mode() == Mode::Fault);
    r.check_off();
    r.arm();
    r.packet().cmd_vx = 0.2f;
    r.tick();
    CHECK(r.out.wheels[1] < 0);
    r.in.rc.stick.vy = 0.4f;
    r.tick();
    CHECK(r.mode() == Mode::Manual && r.out.wheels[0] > 0 && (r.t.flags & 16));
    r.in.rc.stick = {};
    r.tick(300);
    r.check_off();
    r.in.rc.online = false;
    r.tick();
    CHECK(r.fault() == Fault::RcLost);
    r.in.rc.online = true;
    r.tick();
    CHECK(r.mode() == Mode::Fault);
    r.check_off();

    Rig manual;
    manual.in.rc.automatic = false;
    manual.in.host.reset();
    manual.arm();
    manual.in.rc.stick.vx = 0.5f;
    manual.tick();
    CHECK(manual.mode() == Mode::Manual && manual.out.wheels[2] > 0);
    manual.in.rc.pause = true;
    manual.tick();
    manual.check_off();

    Rig disabled;
    disabled.config = Config{};
    disabled.arm();
    disabled.request(Action::Shoot);
    CHECK(disabled.result() == Result::Rejected && disabled.t.power == 0);
    disabled.check_off();
}

void actuator_tests();
void launcher_tests();

void commissioning() {
    Rig r;
    r.config.air_checkout = true;
    CHECK(!valid_config(r.config));
    r.config.drive_enabled = r.config.launch_enabled = r.config.reach_enabled = false;
    CHECK(valid_config(r.config));
    r.in.rc.automatic = false;
    r.in.host.reset();
    r.arm();
    r.in.rc.air_test = AirTest::Claw;
    r.tick();
    CHECK(r.out.air == 3 && r.phase() == Phase::AirCheck);
    r.tick(230);
    r.check_off();
    r.in.rc.air_test = AirTest::Push;
    r.tick();
    r.check_off();
    r.in.rc.air_test = AirTest::None;
    r.tick();
    r.in.rc.air_test = AirTest::Push;
    r.tick();
    CHECK(r.out.air == 9);
    r.in.rc.permit = false;
    r.tick();
    r.check_off();

    Rig bench;
    bench.config.drive_enabled = bench.config.air_enabled = bench.config.reach_enabled = false;
    bench.config.fixed_rig = true;
    CHECK(valid_config(bench.config));
    bench.in.sensors.limits.reach_wired = false;
    bench.in.sensors.online = LaunchA | LaunchB | Encoder;
    bench.packet().flags = host_comm::Run | host_comm::BallConfirmed;
    bench.shoot();
    bench.in.sensors.limits.gate_home = false;
    bench.in.sensors.limits.gate_out = true;
    ++bench.in.sensors.limits.out_count;
    bench.in.sensors.travel_m = bench.config.launch.end_m;
    bench.update_motors = false; // 门前读到的 0 rpm 不能作为制动完成的依据
    bench.tick(80);
    CHECK(bench.phase() == Phase::ReverseWait && bench.out.launch_rpm == 0);
    bench.update_motors = true;
    bench.in.sensors.launch = {100, 100};
    bench.tick(80);
    CHECK(bench.phase() == Phase::ReverseWait && bench.out.launch_rpm == 0);
    bench.tick(300);
    CHECK(bench.fault() == Fault::Timeout);
    bench.check_off();
}

void robustness() {
    Rig pass;
    pass.arm();
    pass.packet().hoop_mm = 0;
    pass.request(Action::Pass);
    CHECK(pass.phase() == Phase::Outward);
    pass.in.rc.stick.vx = 0.4f;
    pass.tick();
    CHECK(pass.mode() == Mode::Fault && pass.result() == Result::Aborted);
    pass.check_off();
    CHECK(pass.out.launch_rpm == 0 && pass.out.air == 0);
    pass.in.rc.stick = {};
    pass.tick(200);
    pass.check_off();

    Rig wrap;
    wrap.in.now = 0xFFFFFFD0U;
    wrap.shoot();
    wrap.in.sensors.air.faults = 4;
    wrap.tick();
    CHECK(wrap.result() == Result::Aborted);
    wrap.check_off();

    Rig arm;
    arm.arm();
    arm.request(Action::Load);
    arm.in.sensors.limits.inner = true;
    arm.tick();
    CHECK(arm.fault() == Fault::Limits);
    arm.check_off();

    Rig driver;
    driver.in.rc.automatic = false;
    driver.arm();
    driver.in.rc.manual_action = Action::Dribble;
    driver.tick(1500);
    CHECK(driver.result() == Result::Done && driver.t.bounces == 1);
    driver.check_off();
}

void air_and_limit_timing() {
    Rig rig;
    rig.arm();
    rig.request(Action::Dribble);
    rig.tick(kLimitDebounceMs);
    CHECK(rig.phase() == Phase::Settle);

    // 推杆请求刚变更，旧回报不能提前启动推出计时。
    rig.tick(201);
    CHECK(rig.phase() == Phase::Push);
    rig.respond = false;
    rig.tick(kAirAckMs - 1);
    CHECK(rig.phase() == Phase::Push);
    rig.respond = true;
    rig.tick();
    CHECK(rig.in.sensors.air.actual == rig.out.air);
    rig.tick(rig.config.reach.push_ms - 1);
    CHECK(rig.phase() == Phase::Push);
    rig.tick();
    CHECK(rig.phase() == Phase::Catch);

    Rig bounce;
    bounce.arm();
    bounce.request(Action::Extend);
    bounce.tick(5);
    bounce.in.sensors.limits.outer = false;
    bounce.tick();
    CHECK(bounce.fault() == Fault::Limits && bounce.result() == Result::Aborted);
    bounce.check_off();
}

void ball_cycle() {
    Rig r;
    r.arm();
    r.request(Action::DoubleDribble);
    unsigned pushes = 0;
    unsigned cycles = 0;
    bool pushed = false;
    while (r.result() == Result::Running && cycles++ < 4000) {
        r.tick();
        const bool active = r.out.air & kSim.air.push_valve.bit();
        if (active && !pushed) ++pushes;
        if (active) CHECK(r.out.air == 11);
        pushed = active;
    }
    CHECK(pushes == 2 && r.t.bounces == 2 && r.result() == Result::Done);
    r.check_off();
    r.request(Action::Load, 2);
    r.tick();
    CHECK(r.out.reach_rad_s > 0);
    auto& l = r.in.sensors.limits;
    l.outer = false;
    l.inner = true;
    r.tick(50);
    CHECK(r.phase() == Phase::Settle);
    r.tick(410);
    CHECK(r.phase() == Phase::Clear && r.out.reach_rad_s < 0 && r.out.air == 3);
    l.inner = false;
    l.outer = true;
    r.tick(60);
    CHECK(r.result() == Result::Done && r.in.sensors.air.actual == 0);
    r.check_off();

    Rig fail;
    fail.arm();
    fail.request(Action::Dribble);
    fail.tick(280);
    CHECK(fail.out.air != 0);
    fail.respond = false;
    fail.tick(50);
    CHECK(fail.fault() == Fault::Air);
    fail.check_off();

    Rig limit;
    limit.arm();
    limit.request(Action::Home);
    limit.in.sensors.limits.outer = false;
    limit.tick(2550);
    CHECK(limit.fault() == Fault::Timeout);
    limit.check_off();
}

} // namespace test

int simulate();

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--simulate") return simulate();
    test::chassis();
    test::wheel_drive();
    test::remote_controls();
    test::arbitration();
    test::launcher_tests();
    test::actuator_tests();
    test::air_and_limit_timing();
    test::ball_cycle();
    test::commissioning();
    test::robustness();
    protocol_tests();
    std::printf("Control and wire tests passed (%u checks).\n", checks);
}
