#include "memory_map.h"
#include "robot.hpp"
#include "rtos_task.hpp"
#include "rtos_utility.hpp"

namespace {
std::uint16_t air_request() {
    const rtos::CriticalSection guard;
    return robot::actuators.air(rtos::now_ms());
}

void set_air(std::uint16_t mask) {
    for (std::size_t i = 0; i < std::size(robot::air_channels); ++i) {
        const auto bits = air_ctrl::channel_bits(i);
        auto& channel = robot::air_channels[i];
        channel.set_out1((mask & bits.out1) != 0);
        channel.set_out2((mask & bits.out2) != 0);
    }
}

constexpr auto kRs485Comm = [] {
    if constexpr (!r3::kRobot.air_enabled && !r3::kRobot.inspect_air) {
        vTaskDelete(nullptr);
        return;
    }
    while (!robot::rs4851_bus.init())
        rtos::delay(1);
    while (true) {
        const auto begin_tick = rtos::now_tick();
        set_air(air_request());
        // DMA 正忙时也可能返回 false，在线状态以带 CRC 的应答为准。
        (void)robot::rs4851_bus.periodic();
        robot::air_feedback.publish(robot::air_ctrl_node.feedback());
        rtos::delay_until(begin_tick + 1U);
    }
};
} // namespace

RAM_D1_BSS(rs485_comm_task)
rtos::Task<"rs485_comm", kRs485Comm, 1536 * 4, rtos::TaskPriority::Normal> rs485_comm_task;
