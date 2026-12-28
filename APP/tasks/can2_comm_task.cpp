#include "can_comm.hpp"

namespace {
void set_reach(const r3::MotorCmd& cmd) {
    auto& motor = robot::reach_motor;
    auto& pid = robot::reach_pid;
    const float target = cmd.out.reach_rad_s * robot::kReach.sign;
    if (target == 0) {
        motor.disable();
        pid.reset();
        return;
    }
    const float current = pid.calculate(cmd.reach_fb_rad_s, target);
    motor.enable();
    if (!motor.set_output_command({.current_ma = current})) motor.disable();
}

constexpr auto kCan2Comm = [] {
    const auto& cfg = robot::kReach;
    robot::reach_motor.init(cfg.reduction, cfg.current_limit_ma);
    robot::reach_pid.configure({.kp = cfg.kp, .max_out = cfg.current_limit_ma});
    robot::run_can<r3::Bus::Reach, set_reach>(robot::can2_bus);
};
} // namespace

RAM_D1_BSS(can2_comm_task)
rtos::Task<"can2_comm", kCan2Comm, 2048 * 4, rtos::TaskPriority::AboveNormal> can2_comm_task;
