#pragma once

#include "rs485_bus.hpp"
#include "rs485_device.hpp"
#include "asserter.hpp"

#include <cstdint>

class AirCtrlNode;

class AirCtrlDriver {
    friend class AirCtrlNode;
public:
    enum class Channel : uint8_t {
        CH1 = 0,
        CH2 = 1,
        CH3 = 2,
        CH4 = 3,
        CH5 = 4
    };

    AirCtrlDriver(AirCtrlNode& node, Channel channel);
    AirCtrlDriver(const AirCtrlDriver&) = delete;
    AirCtrlDriver operator=(const AirCtrlDriver&) = delete;

    /// @brief 设置第一路输出的开关状态。
    void set_out1(bool on) { m_out1_on = on; }

    /// @brief 设置第二路输出的开关状态。
    void set_out2(bool on) { m_out2_on = on; }

    /// @brief 切换第一路输出的开关状态。
    void toggle_out1() { m_out1_on = !m_out1_on; }

    /// @brief 切换第二路输出的开关状态。
    void toggle_out2() { m_out2_on = !m_out2_on; }

    /// @brief 读取第一路输出的设定状态。
    [[nodiscard]] bool is_out1_on() const { return m_out1_on; }

    /// @brief 读取第二路输出的设定状态。
    [[nodiscard]] bool is_out2_on() const { return m_out2_on; }

private:
    AirCtrlNode& m_node;
    Channel m_channel{Channel::CH1};

    bool m_out1_on{false};
    bool m_out2_on{false};
};
