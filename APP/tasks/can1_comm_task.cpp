#include "can_comm.hpp"

namespace {
void set_wheels(const r3::MotorCmd& cmd) {
    for (std::size_t i = 0; i < robot::wheels.size(); ++i) {
        auto& motor = *robot::wheels[i];
        motor.enable();
        motor.set_rpm(cmd.out.wheels[i]);
    }
}

constexpr auto kCan1Comm = [] { robot::run_can<r3::Bus::Chassis, set_wheels>(robot::can1_bus); };
} // namespace

RAM_D1_BSS(can1_comm_task)
rtos::Task<"can1_comm", kCan1Comm, 2048 * 4, rtos::TaskPriority::AboveNormal> can1_comm_task;
