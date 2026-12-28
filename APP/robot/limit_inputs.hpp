#pragma once

#include "robot_types.hpp"

namespace robot {

/// @brief 读取 CubeMX 命名输入。板上未分配的端点始终报告未接线。
[[nodiscard]] r3::Limits read_limits();

} // namespace robot
