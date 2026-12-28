#pragma once

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#include <cstdint>

namespace rtos {

/** @brief 毫秒超时参数的永久等待值 */
inline constexpr std::uint32_t wait_forever = 0xFFFFFFFFU;

/**
 * @brief 构造时进入临界区，析构时退出；支持任务和中断上下文及嵌套使用。
 * @note 在栈上创建，生命周期内不能阻塞；任务中应在调度器启动后使用，
 *       中断优先级须满足 FreeRTOS API 的调用要求。
 */
class [[nodiscard]] CriticalSection {
public:
    CriticalSection() noexcept : m_is_isr(__get_IPSR() != 0U) {
        if (m_is_isr) {
            m_interrupt_mask = taskENTER_CRITICAL_FROM_ISR();
        } else {
            taskENTER_CRITICAL();
        }
    }

    ~CriticalSection() noexcept {
        if (m_is_isr) {
            taskEXIT_CRITICAL_FROM_ISR(m_interrupt_mask);
        } else {
            taskEXIT_CRITICAL();
        }
    }

    CriticalSection(const CriticalSection&) = delete;
    CriticalSection& operator=(const CriticalSection&) = delete;
    CriticalSection(CriticalSection&&) = delete;
    CriticalSection& operator=(CriticalSection&&) = delete;

private:
    const bool m_is_isr;
    UBaseType_t m_interrupt_mask{0};
};

/** @brief 判断是否处于中断上下文，或调度器启动后中断已被屏蔽。 */
[[nodiscard]] inline bool is_irq_context() noexcept {
    if (__get_IPSR() != 0U) {
        return true;
    }

    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        return false;
    }

    return (__get_PRIMASK() != 0U) || (__get_BASEPRI() != 0U);
}

/** @brief 获取当前 RTOS tick，按上下文选择 FreeRTOS 读取接口。 */
[[nodiscard]] inline std::uint32_t now_tick() noexcept {
    const auto tick = is_irq_context() ? xTaskGetTickCountFromISR() : xTaskGetTickCount();
    return static_cast<std::uint32_t>(tick);
}

/** @brief 获取当前 RTOS 毫秒时间，允许 uint32_t 自然回绕。 */
[[nodiscard]] inline std::uint32_t now_ms() noexcept {
    return static_cast<std::uint32_t>(now_tick() * portTICK_PERIOD_MS);
}

/** @brief 将毫秒超时转换为 RTOS tick，保留永久等待语义 */
[[nodiscard]] inline constexpr TickType_t ms_to_ticks(std::uint32_t timeout_ms) noexcept {
    return timeout_ms == wait_forever ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
}

}  // namespace rtos
