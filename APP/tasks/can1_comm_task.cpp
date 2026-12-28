#include "can_comm.hpp"

#include <array>
#include <cmath>

namespace {
void stop_wheels() {
    for (auto* motor : robot::wheels) motor->disable();
}

void set_wheels(const r3::MotorCmd& cmd) {
    // 停机、跨周期或整车零速时清电流和积分。行驶中单轮零速仍要跟踪。
    if (cmd.out.wheels == std::array<float, 3>{}) {
        stop_wheels();
        return;
    }

    // 使用控制任务采到的同一组反馈，避免在算三路 PI 时重新读取 CAN 中断数据。
    const auto& cfg = robot::kDrive;
    for (std::size_t i = 0; i < robot::wheels.size(); ++i) {
        auto& motor = *robot::wheels[i];
        const float measured = cfg.motor_rad_s(i, cmd.wheel_fb_rpm[i]);
        const float target = cfg.motor_rad_s(i, cmd.out.wheels[i]);
        if (!std::isfinite(measured) || !std::isfinite(target)) {
            stop_wheels();
            return;
        }
        const float current = motor.m_speed_pid.calculate(measured, target);
        if (!motor.set_output_command({.current_ma = current})) {
            stop_wheels();
            return;
        }
        motor.enable();
    }
}

constexpr auto kCan1Comm = [] {
    const auto& cfg = robot::kDrive;
    for (auto* motor : robot::wheels) {
        motor->init(cfg.reduction, cfg.current_limit_ma);
        motor->m_speed_pid.configure({
            .kp = cfg.kp,
            .ki = cfg.ki,
            .max_out = cfg.current_limit_ma,
            .integral_limit = cfg.current_limit_ma,
            .improvement = PidController::make_improvements({PidController::integral_limit}),
        });
    }
    robot::run_can<r3::Bus::Chassis, set_wheels>(robot::can1_bus);
};
} // namespace

RAM_D1_BSS(can1_comm_task)
rtos::Task<"can1_comm", kCan1Comm, 2048 * 4, rtos::TaskPriority::AboveNormal> can1_comm_task;
