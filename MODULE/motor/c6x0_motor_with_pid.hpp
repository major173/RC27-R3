#pragma once

#include "c6x0.hpp"
#include "pid_controller.hpp"
#include "static_string.hpp"
#include "viewer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string_view>
#include <type_traits>

/**
 * @brief 带 PID 的 C6x0 电机。
 * @tparam EnablePositionLoop 启用时支持位置速度双环及仅速度环，禁用时只有速度环。
 */
template <bool EnablePositionLoop = false>
class C6x0MotorWithPid : public C6x0Motor {
    struct EmptyPidController {};
    using OptionalPidController = std::conditional_t<
        EnablePositionLoop,
        PidController,
        EmptyPidController
    >;

    template <StaticString Suffix>
    static auto pid_name(std::string_view name) {
        using Name = StaticString<viewer::Service::kNameSize - 1>;
        if (name.empty()) return Name{};
        Name result{name};
        result.try_append(Suffix);
        return result;
    }

public:
    /** @brief 单环模式。 */
    C6x0MotorWithPid(
        C6x0Bus& bus,
        C6x0Model model,
        std::uint8_t motor_id,
        const PidController::Config& speed_config = {}
    ) requires (!EnablePositionLoop)
        : C6x0MotorWithPid(bus, model, std::string_view{}, motor_id, speed_config) {}

    C6x0MotorWithPid(
        C6x0Bus& bus,
        C6x0Model model,
        std::string_view motor_name,
        std::uint8_t motor_id,
        const PidController::Config& speed_config = {}
    ) requires (!EnablePositionLoop)
        : C6x0Motor(bus, model, motor_id),
          m_speed_pid(pid_name<"_speed">(motor_name).c_str(), speed_config) {}

    /** @brief 双环模式。位置目标单位是 rad，速度环目标单位是 rad/s。 */
    C6x0MotorWithPid(
        C6x0Bus& bus,
        C6x0Model model,
        std::uint8_t motor_id,
        const PidController::Config& speed_config = {},
        const PidController::Config& position_config = {}
    ) requires (EnablePositionLoop)
        : C6x0MotorWithPid(bus, model, std::string_view{}, motor_id, speed_config, position_config) {}

    C6x0MotorWithPid(
        C6x0Bus& bus,
        C6x0Model model,
        std::string_view motor_name,
        std::uint8_t motor_id,
        const PidController::Config& speed_config = {},
        const PidController::Config& position_config = {}
    ) requires (EnablePositionLoop)
        : C6x0Motor(bus, model, motor_id),
          m_speed_pid(pid_name<"_speed">(motor_name).c_str(), speed_config),
          m_position_pid(pid_name<"_pos">(motor_name).c_str(), position_config) {}

    /** @brief 禁用电机、清零电流并重置已启用的 PID。 */
    void disable() noexcept override {
        C6x0Motor::disable();
        reset_pid();
    }

    /** @brief 仅通过速度环计算电流，目标为输出端速度，单位 rad/s。
     * @param current_feedforward_ma 可选电流前馈，单位 mA。
     */
    void calculate_speed_and_output(float target_speed_rad_s,float current_feedforward_ma = 0.0F) {
        if (!is_enabled() || !is_online() || !std::isfinite(target_speed_rad_s) || !std::isfinite(current_feedforward_ma)) {
            clear_output();
            return;
        }

        const float current_ma = m_speed_pid.calculate(get_current_speed(), target_speed_rad_s,current_feedforward_ma);
        (void)set_output_command({.current_ma = current_ma});
    }

    /** @brief 通过位置速度双环计算电流，目标为输出端累计位置，单位 rad。
     * @param target_pos_rad 输出端累计位置目标。
     * @param speed_feedforward_rad_s 可选速度前馈，来自位置轨迹的一阶导数；本类不做规划。
     */
    void calculate_pos_and_output(float target_pos_rad, float speed_feedforward_rad_s = 0.0F,float current_feedforward_ma = 0.0F)
        requires (EnablePositionLoop) {
        if (!is_enabled() || !is_online() || !std::isfinite(target_pos_rad) ||
            !std::isfinite(speed_feedforward_rad_s) || !std::isfinite(current_feedforward_ma)) {
            clear_output();
            return;
        }

        const float speed_limit = std::abs(m_position_pid.config().max_out.load());
        const float target_speed = std::clamp(
            m_position_pid.calculate(get_current_sum_pos(), target_pos_rad) + speed_feedforward_rad_s,
            -speed_limit, speed_limit);
        calculate_speed_and_output(target_speed,current_feedforward_ma);
    }

    /** @brief 重置已启用的 PID 状态；下次计算仅建立采样基准。 */
    void reset_pid() noexcept {
        m_speed_pid.reset();
        if constexpr (EnablePositionLoop) m_position_pid.reset();
    }

    PidController m_speed_pid;
    // no_unique_address 使得空类大小可以优化为 0 字节，并且共享地址
    [[no_unique_address]] OptionalPidController m_position_pid;

private:
    void clear_output() noexcept {
        (void)set_output_command({.current_ma = 0.0f});
        reset_pid();
    }
};
