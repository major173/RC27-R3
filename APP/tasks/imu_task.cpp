#include "memory_map.h"
#include "robot.hpp"
#include "rtos_task.hpp"

RAM_D1_BSS(imu_task)
rtos::Task<"imu", ([] {
    while (!robot::imu.init()) { rtos::delay(1); }
    while (true) {
        robot::imu.periodic_without_delay();
    }
}), 2048 * 4, rtos::TaskPriority::AboveNormal> imu_task;
