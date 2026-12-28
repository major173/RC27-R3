#include "limit_inputs.hpp"

#include "main.h"
#include "robot_config.hpp"

#include <atomic>

namespace {
#if defined(R3_INNER_Pin) && defined(R3_OUTER_Pin)
constexpr bool kReachWired = true;
#else
constexpr bool kReachWired = false;
#endif

#if defined(R3_GATE_OUT_Pin) && defined(R3_GATE_HOME_Pin)
constexpr bool kGatesWired = true;
static_assert(R3_GATE_OUT_Pin != R3_GATE_HOME_Pin, "G1 and G2 must use distinct EXTI lines");
std::atomic<std::uint32_t> g_out_edges{};
std::atomic<std::uint32_t> g_home_edges{};
#else
constexpr bool kGatesWired = false;
#endif

static_assert(!r3::kRobot.reach_enabled || kReachWired, "CubeMX: configure R3_INNER and R3_OUTER");
static_assert(!r3::kRobot.launch_enabled || kGatesWired,
              "CubeMX: configure R3_GATE_OUT and R3_GATE_HOME");
static_assert(!r3::kRobot.launch_enabled || r3::kRobot.fixed_rig || kReachWired,
              "Mounted launcher needs an independent reach-clear signal");
} // namespace

#if defined(R3_GATE_OUT_Pin) && defined(R3_GATE_HOME_Pin)
// 两路均使用上升沿 EXTI。中断只累计事件，所有换向与故障处理在 1 ms 任务中执行。
extern "C" void HAL_GPIO_EXTI_Callback(std::uint16_t pin) {
    if (pin == R3_GATE_OUT_Pin) g_out_edges.fetch_add(1, std::memory_order_relaxed);
    if (pin == R3_GATE_HOME_Pin) g_home_edges.fetch_add(1, std::memory_order_relaxed);
}
#endif

r3::Limits robot::read_limits() {
    r3::Limits limits{.reach_wired = kReachWired, .gates_wired = kGatesWired};
#if defined(R3_INNER_Pin) && defined(R3_OUTER_Pin)
    limits.inner = HAL_GPIO_ReadPin(R3_INNER_GPIO_Port, R3_INNER_Pin) == GPIO_PIN_RESET;
    limits.outer = HAL_GPIO_ReadPin(R3_OUTER_GPIO_Port, R3_OUTER_Pin) == GPIO_PIN_RESET;
#endif
#if defined(R3_GATE_OUT_Pin) && defined(R3_GATE_HOME_Pin)
    limits.gate_out = HAL_GPIO_ReadPin(R3_GATE_OUT_GPIO_Port, R3_GATE_OUT_Pin) == GPIO_PIN_SET;
    limits.gate_home = HAL_GPIO_ReadPin(R3_GATE_HOME_GPIO_Port, R3_GATE_HOME_Pin) == GPIO_PIN_SET;
    limits.out_count = g_out_edges.load(std::memory_order_relaxed);
    limits.home_count = g_home_edges.load(std::memory_order_relaxed);
#endif
    return limits;
}
