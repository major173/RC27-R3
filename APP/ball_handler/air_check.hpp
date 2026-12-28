#pragma once

#include "config_types.hpp"
#include "robot_types.hpp"

namespace r3 {

/// @brief 独立气路点检。SC 每次离开中位仅给一个短脉冲，回中立即断开。
class AirCheckout {
public:
    [[nodiscard]] bool active() const {
        return m_state == State::Pulse || m_state == State::Closing;
    }

    /// @brief 先确认输出断开，脉冲结束后等到节点回读全关、SC 回中才允许下一次。
    Fault periodic(const Inputs& in, const AirMap& map, Outputs& out) {
        const auto& air = in.sensors.air;
        const auto mask = map.mask();
        if (!air.ready(in.now, mask)) return Fault::Air;

        const auto actual = air.actual & mask;
        const auto command = in.rc.air_test;
        switch (m_state) {
        case State::Closing:
            if (!actual)
                m_state = State::WaitNeutral;
            else if (in.now - m_start_ms >= kAirAckMs)
                return Fault::Air;
            return Fault::None;

        case State::WaitNeutral:
            if (actual) return Fault::Air;
            if (command == AirTest::None) m_state = State::Idle;
            return Fault::None;

        case State::Idle:
            if (actual) return Fault::Air;
            if (command == AirTest::None) return Fault::None;
            m_output = map.demand(command == AirTest::Claw, command == AirTest::Push);
            m_test = command;
            m_start_ms = in.now;
            m_state = State::Pulse;
            break;

        case State::Pulse:
            break;
        }

        const auto elapsed_ms = in.now - m_start_ms;
        if (actual != m_output && elapsed_ms >= kAirAckMs) return Fault::Air;
        if (command != m_test || elapsed_ms >= kPulseMs) {
            m_state = State::Closing;
            m_start_ms = in.now;
            m_output = 0;
        }
        out.air = m_output;
        return Fault::None;
    }

private:
    enum class State : std::uint8_t { Idle, Pulse, Closing, WaitNeutral };
    static constexpr std::uint32_t kPulseMs = 200;

    State m_state{State::Idle};
    AirTest m_test{};
    std::uint16_t m_output{};
    std::uint32_t m_start_ms{};
};

} // namespace r3
