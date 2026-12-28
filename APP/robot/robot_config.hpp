#pragma once

#include "config_types.hpp"

namespace r3 {

/// @brief 唯一现场配置入口。未核对实物时保持所有动力关闭。
/// @note 方向、传动比、超时等未覆盖字段沿用 config_types.hpp 中的默认值，装车前逐项复核。
inline constexpr Config kRobot{
    .drive_enabled = false,
    .reach_enabled = false,
    .air_enabled = false,
    .launch_enabled = false,
    .air_checkout = false, // 单独点检气路，所有电机须关闭
    .inspect_air = false,  // 只轮询节点，不请求输出
    .fixed_rig = false,    // 仅限拆离整车的独立固定发射台

    // 气控板丝印 {通道, 输出}，{0, 0} 表示没有接线。
    .air =
        {
            .node = 1,
            .claw_valve = {},
            .push_valve = {},
            .claw_pump = {},
            .push_pump = {},
        },

    // 以下零值为未标定项，不能直接启用对应动力。
    .drive =
        {
            .radius_m = 0,
            .arm_m = 0,
            .sign = {1, 1, 1}, // 前、左、右，按实车旋向核对
            .max_wheel_rpm = 0,
            .kp = 0,
            .ki = 0, // 先调比例，确认需要积分后再加
            .current_limit_ma = 0,
        },
    .reach =
        {
            .speed_rad_s = 0,
            .travel_limit_rad = 0,
            .kp = 0,
            .current_limit_ma = 0,
        },
    .launch =
        {
            .home_m = 0,
            .end_m = 0,
            .gate_tolerance_m = 0,
            .max_rpm = 0,
            .return_rpm = 0,
            .max_pair_error_rpm = 0,
            .min_range_m = 0,
            .max_range_m = 0,
            .hoop_mm = 2400,
            .brake_ma = 0, // 0 表示不请求制动电流
        },
};

// 分组报错，现场更换参数时可以直接定位至对应机构。
static_assert(kRobot.valid_modes(), "R3: incompatible checkout, inspection or fixed-rig mode");
static_assert(kRobot.valid_air(), "R3: check AirCTRL node, channel mapping and valve timing");
static_assert(kRobot.drive.valid(kRobot.drive_enabled),
              "R3: check wheel geometry, direction, speed PI and C620 current limit");
static_assert(kRobot.reach.valid(kRobot.reach_enabled), "R3: check reach stroke, PID and timeout");
static_assert(kRobot.launch.valid(kRobot.launch_enabled),
              "R3: check launcher gates, RPM and timing");

} // namespace r3
