#pragma once

#include "config_types.hpp"
#include "robot_types.hpp"

#include <optional>

namespace r3 {

/// @brief 伸缩、拍球与装球共用一套机构。一次只接受一个动作。
class BallHandler {
public:
    /// @brief 校验动作所需的传感器和气路，选定第一段行程。
    Fault start(Action action, const Inputs& in, const Config& cfg);

    /// @brief 每周期推进一次。等待节点回读和限位消抖时不阻塞任务。
    Fault periodic(const Inputs& in, const Config& cfg, Outputs& out);

    [[nodiscard]] Phase phase() const { return m_phase; }
    [[nodiscard]] std::uint8_t bounces() const { return m_bounces; }
    void stop() { m_phase = Phase::Idle; }

private:
    [[nodiscard]] bool uses_air() const;
    void enter(Phase phase, const Inputs& in);
    Fault check(const Inputs& in, const Config& cfg) const;
    Fault move(const Inputs& in, const ReachConfig& reach, Outputs& out);
    Fault hold(const Inputs& in, const ReachConfig& reach, std::uint32_t elapsed_ms);

    Action m_action{Action::None};
    Phase m_phase{Phase::Idle};
    std::uint8_t m_bounces{};
    float m_start_rad{};
    std::uint32_t m_start_ms{};
    std::optional<std::uint32_t> m_limit_ms;
    std::optional<std::uint32_t> m_ack_ms;
};

} // namespace r3
