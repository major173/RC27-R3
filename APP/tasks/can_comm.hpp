#pragma once

#include "asserter.hpp"
#include "robot.hpp"
#include "rtos_task.hpp"
#include "rtos_utility.hpp"

namespace robot {

/// @brief 每条 CAN 由一个任务初始化和发送。观测模式只保留接收中断。
template <r3::Bus Id, auto Apply> void run_can(CanBus& bus) {
    static_assert(configTICK_RATE_HZ == 1000U);
    RUNTIME_ASSERT(bus.init());
    if constexpr (!r3::Actuators{r3::kRobot}.enabled(Id)) {
        vTaskDelete(nullptr);
    } else {
        while (true) {
            std::uint32_t begin_tick;
            r3::MotorCmd cmd;
            {
                // 周期起点与目标必须来自同一次采样，避免跨 tick 后重复消费。
                const rtos::CriticalSection guard;
                begin_tick = rtos::now_tick();
                cmd = actuators.read(Id, begin_tick);
            }

            // PID、组帧和 HAL 提交都在临界区外。计算跨周期时改发零目标。
            Apply(cmd);
            if (rtos::now_tick() != begin_tick) Apply({});
            const bool ok = bus.periodic();
            {
                const rtos::CriticalSection guard;
                actuators.finish(Id, cmd.seq, rtos::now_ms(), ok);
            }
            rtos::delay_until(begin_tick + 1U);
        }
    }
}

} // namespace robot
