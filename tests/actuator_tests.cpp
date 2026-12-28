#include "actuators.hpp"
#include "test_support.hpp"

namespace test {

void actuator_tests() {
    constexpr Actuators observe{Config{}};
    static_assert(!observe.enabled(Bus::Chassis));
    static_assert(!observe.enabled(Bus::Reach));
    static_assert(!observe.enabled(Bus::Launch));

    Inputs in{};
    in.now = 0xFFFFFFFEU;
    in.sensors.wheels = {8, -9, 10};
    in.sensors.reach_motor_rad_s = 1.25f;
    const Outputs out{.wheels = {1, 2, 3}, .reach_rad_s = -1, .launch_rpm = 500, .air = 3};
    Actuators tx{kSim};
    CHECK(tx.tx_ok());
    tx.publish(in, out);
    const auto drive = tx.read(Bus::Chassis, in.now);
    const auto reach = tx.read(Bus::Reach, in.now);
    const auto launch = tx.read(Bus::Launch, in.now);
    CHECK(drive.seq == reach.seq && drive.seq == launch.seq);
    CHECK(drive.out.wheels == out.wheels && launch.out.launch_rpm == out.launch_rpm);
    CHECK(drive.wheel_fb_rpm == in.sensors.wheels);
    CHECK(reach.reach_fb_rad_s == in.sensors.reach_motor_rad_s);
    CHECK(reach.out.reach_rad_s == out.reach_rad_s);

    // 不要求 CAN 任务固定先后顺序。漏发、重复回报均不能提前放行。
    tx.finish(Bus::Launch, launch.seq, in.now, true);
    tx.finish(Bus::Chassis, drive.seq, in.now, true);
    tx.finish(Bus::Chassis, drive.seq, in.now, true);
    CHECK(!tx.tx_ok() && tx.air(in.now) == 0);
    CHECK(tx.read(Bus::Chassis, in.now).out.wheels[0] == 0);
    tx.finish(Bus::Reach, reach.seq, in.now, true);
    CHECK(tx.tx_ok() && tx.air(in.now) == out.air);
    CHECK(tx.air(in.now + 9) == out.air && tx.air(in.now + 10) == 0);

    // 下一轮的目标不接受上一轮的回报。失败后同一轮补报成功也不能放行。
    ++in.now;
    tx.publish(in, out);
    const auto seq = tx.read(Bus::Reach, in.now).seq;
    tx.finish(Bus::Chassis, seq, in.now, true);
    tx.finish(Bus::Reach, seq, in.now, true);
    tx.finish(Bus::Launch, launch.seq, in.now, true);
    CHECK(!tx.tx_ok() && tx.air(in.now) == 0);
    CHECK(tx.read(Bus::Launch, in.now + 1).out.launch_rpm == 0);
    tx.finish(Bus::Launch, seq, in.now, false);
    tx.finish(Bus::Launch, seq, in.now, true);
    CHECK(!tx.tx_ok() && tx.air(in.now) == 0);

    // 序号没变，但最后一条总线已经跨过 1 ms 窗口，仍然视为超时。
    tx.publish(in, out);
    const auto late = tx.read(Bus::Launch, in.now);
    tx.finish(Bus::Chassis, late.seq, in.now, true);
    tx.finish(Bus::Reach, late.seq, in.now, true);
    tx.finish(Bus::Launch, late.seq, in.now + 1, true);
    CHECK(!tx.tx_ok() && tx.air(in.now + 1) == 0);

    // 只启用发射的台架不用等待 CAN1、CAN2。
    auto cfg = kSim;
    cfg.drive_enabled = cfg.reach_enabled = cfg.air_enabled = false;
    cfg.fixed_rig = true;
    Actuators bench{cfg};
    ++in.now;
    bench.publish(in, {.launch_rpm = 123});
    const auto shot = bench.read(Bus::Launch, in.now);
    CHECK(shot.out.launch_rpm == 123 && !bench.tx_ok());
    bench.finish(Bus::Launch, shot.seq, in.now, true);
    CHECK(bench.tx_ok());

    cfg.fixed_rig = cfg.launch_enabled = false;
    cfg.air_checkout = cfg.air_enabled = true;
    Actuators air{cfg};
    air.publish(in, {.air = 9});
    CHECK(air.tx_ok() && air.air(in.now) == 9);
    air.publish(in, {.air = 0xFFFF});
    CHECK(air.air(in.now) == cfg.air.mask());

    Actuators disabled{Config{}};
    disabled.publish(in, out);
    CHECK(disabled.air(in.now) == 0);
    CHECK(disabled.read(Bus::Launch, in.now).out.launch_rpm == 0);

    Rig rig;
    rig.shoot();
    tx.publish(rig.in, rig.out);
    rig.in.sensors.tx_failed = !tx.tx_ok(); // 模拟本轮 CAN 任务漏发
    rig.tick();
    CHECK(rig.fault() == Fault::CanTx && rig.result() == Result::Aborted);
    rig.check_off();
}

} // namespace test
