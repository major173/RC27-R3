#include "bsp_dwt.hpp"
#include "logger.hpp"
#include "main.h"
#include "memory_map.h"
#include "robot_config.hpp"
#include "rtos_task.hpp"
#include "task.h"

namespace {

constexpr auto kInitPriority = static_cast<rtos::TaskPriority>(55);

} // namespace

// 公共准备在调度器启动后先于其他任务执行，设备初始化由各业务任务负责。
RAM_D1_BSS(initialization_task)
rtos::Task<"initialization", ([] {
    Dwt::instance().init(SystemCoreClock / 1'000'000U);

    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);

    Logger::log({" "});
    Logger::log({"R3  %s  outputs=0x%02x", GIT_INFO, static_cast<unsigned>(r3::kRobot.power_mask())});

    vTaskDelete(nullptr);
}), 2048 * 4, kInitPriority> initialization_task;
