#pragma once

#include "config_types.hpp"
#include "robot_types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

/// @brief 三只切向全向轮。车体系 x 前、y 左，前轮位于 +x，左右轮位于 ±120°。
class OmniChassis {
public:
    using Command = r3::Twist;

    explicit OmniChassis(const r3::DriveConfig& cfg) : m_cfg(cfg) {}

    /// @brief 将归一化摇杆换算为与上位机一致的车体速度。
    [[nodiscard]] Command manual(Command stick) const {
        return {stick.vx * m_cfg.max_translation, stick.vy * m_cfg.max_translation,
                stick.wz * m_cfg.max_rotation};
    }

    /// @brief 返回前、左、右轮的机械 rpm。方向和传动比只在驱动层换算一次。
    [[nodiscard]] std::array<float, 3> periodic(Command cmd) const {
        constexpr float kSin120 = 0.8660254f;
        if (m_cfg.radius_m <= 0 || m_cfg.max_wheel_rpm <= 0) return {};

        const float speed = std::hypot(cmd.vx, cmd.vy);
        if (speed > m_cfg.max_translation) {
            const float scale = m_cfg.max_translation / speed;
            cmd.vx *= scale;
            cmd.vy *= scale;
        }
        const float wz = std::clamp(cmd.wz, -m_cfg.max_rotation, m_cfg.max_rotation);
        const float spin = m_cfg.arm_m * wz;
        std::array<float, 3> rpm{
            cmd.vy + spin,
            -kSin120 * cmd.vx - 0.5f * cmd.vy + spin,
            kSin120 * cmd.vx - 0.5f * cmd.vy + spin,
        };

        // 某个轮子饱和时三轮等比例缩放，保持运动方向。
        const float to_rpm = 30.0f / (std::numbers::pi_v<float> * m_cfg.radius_m);
        float peak = m_cfg.max_wheel_rpm;
        for (auto& value : rpm) {
            value *= to_rpm;
            peak = std::max(peak, std::abs(value));
        }
        for (auto& value : rpm)
            value *= m_cfg.max_wheel_rpm / peak;
        return rpm;
    }

private:
    const r3::DriveConfig& m_cfg;
};
