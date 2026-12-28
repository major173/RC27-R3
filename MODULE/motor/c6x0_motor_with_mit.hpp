#pragma once

#include "c6x0.hpp"

#include <cstdint>

/**
 * @brief 在主控计算 MIT 力矩目标，通过 C610 / C620 输出电流。
 * @note 位置、速度和力矩均以减速后的输出轴为准，使用名义力矩系数换算电流。
 *       调用方周期执行计算，并负责与反馈接收、总线发送同步。
 */
class C6x0MotorWithMit : public C6x0Motor {
public:
    /** @brief MIT 控制目标；位置与累计位置反馈使用同一个原点，未填写的项为零。 */
    struct Command {
        float position_rad{};   // 输出轴累计位置目标，rad。
        float velocity_rad_s{}; // 输出轴速度目标，rad/s。
        float kp{};             // 位置刚度，N·m/rad。
        float kd{};             // 速度阻尼，N·m·s/rad。
        float torque_ff_nm{};   // 输出轴前馈力矩，N·m。
    };

    /**
     * @brief 登记电机，并使用 M3508 或 M2006 原装减速比；默认不使能。
     * @note C620 配 M3508，减速比为 3591/187；C610 配 M2006，减速比为 36。
     *       自定义总减速比通过继承的 init() 或 set_motor_reduction() 在首次反馈前配置。
     */
    C6x0MotorWithMit(C6x0Bus& bus, C6x0Model model, std::uint8_t motor_id)
        : C6x0Motor(bus, model, motor_id),
          m_rotor_torque_constant(model == C6x0Model::C620
              ? 0.30f / k3508ReductionRatio
              : 0.18f / k2006ReductionRatio) {
        set_motor_reduction(model == C6x0Model::C620 ? k3508ReductionRatio : k2006ReductionRatio);
    }

    /**
     * @brief 用位置刚度、速度阻尼和前馈力矩计算并保存电流目标，需每个控制周期调用。
     * @return 原电流 setter 的结果，表示目标是否被接受，不表示已经发送。
     * @note 沿用基类电流限制和使能行为；本方法不改变使能状态，也不发送 CAN 帧。
     */
    bool calculate_mit_and_output(const Command& command) noexcept {
        const float torque_nm =
            command.kp * (command.position_rad - get_current_sum_pos()) +
            command.kd * (command.velocity_rad_s - get_current_speed()) +
            command.torque_ff_nm;

        const float current_a =
            torque_nm / (m_rotor_torque_constant * m_reduction_ratio);

        return set_output_command({.current_ma = 1000.0f * current_a});
    }

private:
    static constexpr float k3508ReductionRatio = 3591.0f / 187.0f;
    static constexpr float k2006ReductionRatio = 36.0f;

    // 原装输出轴名义力矩系数除以减速比，单位 N·m/A，不补偿传动效率和摩擦。
    const float m_rotor_torque_constant;
};
