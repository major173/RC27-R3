#pragma once

#include "asserter.hpp"
#include "motor_base.hpp"
#include "rtos_utility.hpp"
#include "static_list.hpp"

#include <cstddef>

/**
 * @brief 管理已构造电机的注册链表及周期数量统计，不进行动态内存分配。
 * @note 电机须在调度器启动前构造并持续存活；统计及读取由调用方串行执行或保证同步。
 */
class MotorManager {
    friend class MotorBase;

private:
    inline static constinit StaticList<MotorBase> m_motors{};
    inline static std::size_t m_count{0};
    inline static std::size_t m_online_count{0};

    MotorManager() = delete;

    static void register_motor(MotorBase& motor) noexcept {
        const bool registered = m_motors.push_front(&motor.m_node);
        RUNTIME_ASSERT(registered);
    }

public:
    /** @brief 在任务上下文中遍历所有电机，更新总数量及基于 is_online() 的在线数量。 */
    static void periodic() noexcept {
        std::size_t count{0};
        std::size_t online_count{0};
        m_motors.for_each([&](const MotorBase& motor) {
            ++count;
            if (motor.is_online()) {
                ++online_count;
            }
        });
        taskENTER_CRITICAL();
        m_count = count;
        m_online_count = online_count;
        taskEXIT_CRITICAL();
    }

    /** @brief 获取最近一次 periodic() 统计的电机总数量，首次统计前为 0。 */
    [[nodiscard]] static std::size_t get_count() noexcept { return m_count; }

    /** @brief 获取最近一次 periodic() 统计的在线电机数量，首次统计前为 0。 */
    [[nodiscard]] static std::size_t get_online_count() noexcept { return m_online_count; }
};
