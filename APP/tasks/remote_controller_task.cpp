#include "memory_map.h"
#include "robot.hpp"
#include "rtos_task.hpp"

RAM_D1_BSS(remote_controller_task)
rtos::Task<"remote_controller", ([] {
    while (!robot::remote_controller.init()) { rtos::delay(1); }
    while (true) {
        robot::remote_controller.periodic_without_delay();
    }
}), 2048 * 4, rtos::TaskPriority::AboveNormal> remote_controller_task;
