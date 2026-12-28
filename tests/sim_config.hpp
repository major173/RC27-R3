#pragma once

#include "config_types.hpp"

namespace test {

// 仅 PC 合成数据，无任何实车标定意义。
inline constexpr r3::Config kSim{
    .drive_enabled = true,
    .reach_enabled = true,
    .air_enabled = true,
    .launch_enabled = true,
    .air = {1, {1, 2}, {2, 2}, {1, 1}, {1, 1}},
    .drive = {.radius_m = 0.1f, .arm_m = 0.3f, .max_wheel_rpm = 120,
              .kp = 10, .ki = 2, .current_limit_ma = 100},
    .reach = {.speed_rad_s = 2, .travel_limit_rad = 10, .kp = 8, .current_limit_ma = 30},
    .launch = {.home_m = 0.01f,
               .end_m = 0.41f,
               .gate_tolerance_m = 0.02f,
               .max_rpm = 1000,
               .return_rpm = 120,
               .max_pair_error_rpm = 70,
               .min_range_m = 2,
               .max_range_m = 7,
               .brake_ma = 40}};
static_assert(r3::valid_config(kSim));

} // namespace test
