#include "memory_map.h"
#include "robot.hpp"
#include "robot_io.hpp"
#include "rtos_task.hpp"
#include "rtos_utility.hpp"

namespace {
// 先仲裁，再由 CAN1～3 各自发送。光电门处理和机构时序不等待网络。
constexpr auto kControl = [] {
    static_assert(configTICK_RATE_HZ == 1000U);
    while (true) {
        const auto in = robot::sample();
        const auto out = robot::auto_coordinator.periodic(in);
        robot::publish(in, out);
        rtos::delay_until(in.now + 1U); // 1 tick = 1 ms，以上一次采样为起点
    }
};
} // namespace

RAM_D1_BSS(control_task)
rtos::Task<"r3_control", kControl, 3072 * 4, rtos::TaskPriority::High> control_task;
