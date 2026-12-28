#pragma once

#include "air_check.hpp"
#include "ball_handler.hpp"
#include "launcher.hpp"
#include "omni_chassis.hpp"
#include "robot_types.hpp"

#include <expected>
#include <optional>

namespace auto_mission {

/// @brief 唯一指令仲裁点。机器人与离线回放各自绑定一套机构，控制逻辑相同。
class AutoCoordinator {
public:
    AutoCoordinator(const r3::Config& cfg, OmniChassis& chassis, r3::BallHandler& handler,
                    r3::Launcher& launcher)
        : m_cfg(cfg), m_chassis(chassis), m_handler(handler), m_launcher(launcher) {}

    /// @brief 每毫秒调用。停机或故障时丢弃整个周期的输出。
    [[nodiscard]] r3::Outputs periodic(const r3::Inputs& in);

    /// @brief 从本次采样与已批准的输出生成遥测，不推进状态机。
    [[nodiscard]] host_comm::DownToUpPacket telemetry(const r3::Inputs& in,
                                                      const r3::Outputs& out) const;

private:
    struct Command {
        r3::Action action{};
        OmniChassis::Command velocity{};
    };

    [[nodiscard]] r3::Phase phase() const;
    void stop(r3::Fault reason, r3::Mode next);
    r3::Fault authorize(const r3::Inputs& in);
    [[nodiscard]] std::expected<Command, r3::Fault> select_command(const r3::Inputs& in);
    r3::Fault dispatch(const r3::Inputs& in, r3::Action action);
    r3::Fault execute(const r3::Inputs& in, r3::Outputs& out);

    const r3::Config& m_cfg;
    OmniChassis& m_chassis;
    r3::BallHandler& m_handler;
    r3::Launcher& m_launcher;
    r3::AirCheckout m_checkout;

    r3::Mode m_mode{r3::Mode::Safe};
    r3::Fault m_fault{r3::Fault::None};
    r3::Result m_result{r3::Result::None};
    bool m_released{};    // 见过一次摇杆回中、SD 释放
    bool m_override{};    // 自动驾驶时摇杆接管，直到重新授权
    bool m_auto_switch{}; // 授权瞬间的 SE 档位
    r3::Action m_last_manual{r3::Action::None};
    std::uint16_t m_ready{};

    std::uint32_t m_session{};
    std::uint32_t m_generation{};
    std::uint32_t m_action_id{}; // 包含被拒绝的动作
    std::optional<std::uint32_t> m_last_ms;
};

} // namespace auto_mission
