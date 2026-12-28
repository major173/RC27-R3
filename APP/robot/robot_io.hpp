#pragma once

#include "robot_types.hpp"

namespace robot {

/// @brief 汇集本周期遥控、主机和机械反馈，同时核对上一周期的发送结果。
[[nodiscard]] r3::Inputs sample();

/// @brief 三条 CAN 共用一组目标，网络任务只读取已生成的遥测。
void publish(const r3::Inputs& in, const r3::Outputs& out);

} // namespace robot
