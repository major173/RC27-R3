#include "can_comm.hpp"

namespace {
void set_launch(const r3::MotorCmd& cmd) {
    for (auto* motor : {&robot::launch_a_motor, &robot::launch_b_motor}) {
        motor->enable();
        motor->set_rpm(cmd.out.launch_rpm, cmd.out.brake_ma);
    }
}

constexpr auto kCan3Comm = [] { robot::run_can<r3::Bus::Launch, set_launch>(robot::can3_bus); };
} // namespace

RAM_D1_BSS(can3_comm_task)
rtos::Task<"can3_comm", kCan3Comm, 2048 * 4, rtos::TaskPriority::AboveNormal> can3_comm_task;
