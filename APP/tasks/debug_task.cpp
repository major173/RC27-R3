#include "logger.hpp"
#include "memory_map.h"
#include "motor_manager.hpp"
#include "robot.hpp"
#include "rtos_task.hpp"

// 串口仅用于日志。调试和观测通过 Ozone，运行时不允许串口改写 PID。
RAM_D1_BSS(debug_task)
rtos::Task<"debug", [] {
    Logger::bind(robot::uart3_debug_port);
    std::uint32_t last = 0;
    while (true) {
        const auto now = rtos::now_ms();
        if (now - last >= 100) {
            MotorManager::periodic();
            last = now;
        }
        Logger::periodic();
        rtos::delay(1);
    }
}, 4096, rtos::TaskPriority::Low> debug_task;
