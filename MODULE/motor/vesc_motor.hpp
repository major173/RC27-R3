#pragma once

#include "can_bus.hpp"
#include "motor_base.hpp"
#include "vesc_protocol.hpp"

#include <algorithm>
#include <numbers>

/// @brief 保留 TR2 的总线注册与 MotorManager 在线管理，外部仅使用输出轴机械 rpm。
class VescMotor final : public CanDevice, public MotorBase {
public:
    VescMotor(CanBus& bus, std::uint8_t unit, float poles, float reduction, int sign)
        : CanDevice(bus, 0x900U | unit, true), m_unit(unit), m_scale(poles * reduction * sign) {
        set_motor_reduction(reduction);
    }

    void enable() noexcept override { m_enabled = true; }
    void disable() noexcept override { m_enabled = false; m_target = 0; m_brake = 0; }

    void set_rpm(float rpm, float brake_ma = 0) {
        m_target = rpm;
        m_brake = brake_ma;
    }

    [[nodiscard]] float rpm() const { return m_feedback.rpm; }
    [[nodiscard]] float current_a() const { return m_feedback.current_a; }

    void on_rx(std::uint32_t, const std::uint8_t data[8], std::uint8_t len) override {
        auto fb = vesc::decode({data, len}, m_scale);
        if (!fb) return;
        m_feedback = *fb;
        m_speed = fb->rpm * (std::numbers::pi_v<float> / 30.0f);
        m_raw_speed = m_speed * m_reduction_ratio;
        m_last_feedback_ms = rtos::now_ms();
    }

    [[nodiscard]] bool build_tx(CanBus& bus) override {
        const auto cmd = m_enabled ? vesc::encode(m_unit, m_target, m_scale, m_brake)
                                   : vesc::encode(m_unit, 0, m_scale);
        CanBus::ClassicPack frame{cmd.id, CanBus::Type::Extended};
        std::copy(cmd.data.begin(), cmd.data.end(), frame.m_data);
        return bus.add_can_msg(frame) == 0;
    }

private:
    const std::uint8_t m_unit;
    const float m_scale;
    float m_target{};
    float m_brake{};
    vesc::Feedback m_feedback;
};
