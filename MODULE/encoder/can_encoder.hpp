#pragma once

#include "can_bus.hpp"
#include "rtos_utility.hpp"
#include "travel_encoder.hpp"

/// @brief 只读 CAN 编码器，不主动发送配置帧。
class CanEncoder final : public CanDevice {
public:
    CanEncoder(CanBus& bus, std::uint32_t id) : CanDevice(bus, id, false) {}

    void on_rx(std::uint32_t, const std::uint8_t data[8], std::uint8_t size) override {
        m_sensor.update({data, size}, rtos::now_ms());
    }

    [[nodiscard]] bool build_tx(CanBus&) override { return true; }
    [[nodiscard]] const TravelEncoder& sensor() const { return m_sensor; }

private:
    TravelEncoder m_sensor;
};
