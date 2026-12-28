#include "memory_map.h"
#include "robot.hpp"
#include "rtos_task.hpp"
#include "rtos_utility.hpp"

namespace {
constexpr auto kHostComm = [] {
    while (!robot::host_comm.init())
        rtos::delay(10);
    while (true) {
        const auto begin_tick = rtos::now_tick();
        robot::host_comm.send_telemetry(robot::telemetry.read());
        rtos::delay_until(begin_tick + rtos::ms_to_ticks(5));
    }
};
} // namespace

RAM_D1_BSS(host_comm_task)
rtos::Task<"host_comm", kHostComm, 2048 * 4, rtos::TaskPriority::Normal> host_comm_task;
