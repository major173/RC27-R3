#pragma once

#include "air_ctrl_driver.hpp"
#include "air_ctrl_protocol.hpp"
#include "asserter.hpp"
#include "rtos_utility.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>

/// @brief TR2 气控节点，轮询时插入 GET_INFO。所有调用均由同一通信任务完成。
class AirCtrlNode : public Rs485Device {
    friend class AirCtrlDriver;

public:
    AirCtrlNode(Rs485Bus& bus, std::uint8_t id, std::uint16_t owned_mask)
        : m_id(id), m_mask(owned_mask), m_decoder(id) {
        RUNTIME_ASSERT(id >= 1 && id <= 8 && owned_mask < 1024);
        RUNTIME_ASSERT(bus.register_device(this));
    }

    [[nodiscard]] std::uint8_t id() const noexcept { return m_id; }
    [[nodiscard]] const air_ctrl::Feedback& feedback() const { return m_decoder.feedback(); }

    /// @brief 只写本节点已登记且分配给本车的输出位。无输出权限时只查询。
    [[nodiscard]] bool build_tx(std::span<std::uint8_t> output,
                                std::size_t& size) const noexcept override {
        size = 0;
        const auto emit = [&](const auto& bytes) {
            if (output.size() < bytes.size()) return false;
            std::copy(bytes.begin(), bytes.end(), output.begin());
            size = bytes.size();
            return true;
        };
        const auto now = rtos::now_ms();
        if (!m_queried || now - m_query_ms >= kInfoPeriodMs) {
            m_queried = true;
            m_query_ms = now;
            return emit(air_ctrl::GetInfo::serialize({m_id}));
        }

        std::uint16_t mask = 0;
        std::uint16_t value = 0;
        for (std::size_t i = 0; i < m_drivers.size(); ++i) {
            const auto* driver = m_drivers[i];
            if (!driver) continue;
            const auto bits = air_ctrl::channel_bits(i);
            mask |= bits.mask();
            if (driver->is_out1_on()) value |= bits.out1;
            if (driver->is_out2_on()) value |= bits.out2;
        }
        mask &= m_mask;
        if (!mask) return emit(air_ctrl::PingRequest::serialize({m_id}));
        value &= mask;
        if (!feedback().ready(now, mask)) value = 0;
        return emit(air_ctrl::SetOutputs::serialize({m_id, mask, value}));
    }

    void on_rx(std::span<const std::uint8_t> bytes) override {
        m_decoder.feed(bytes, rtos::now_ms());
    }

private:
    void register_driver(AirCtrlDriver& driver) {
        auto& slot = m_drivers[static_cast<std::size_t>(driver.m_channel)];
        RUNTIME_ASSERT(slot == nullptr);
        slot = &driver;
    }

    static constexpr std::uint32_t kInfoPeriodMs = 100;

    const std::uint8_t m_id;
    const std::uint16_t m_mask;
    air_ctrl::Decoder m_decoder;
    std::array<AirCtrlDriver*, air_ctrl::kChannelCount> m_drivers{};
    mutable std::uint32_t m_query_ms{};
    mutable bool m_queried{};
};

inline AirCtrlDriver::AirCtrlDriver(AirCtrlNode& node, Channel channel)
    : m_node(node), m_channel(channel) {
    RUNTIME_ASSERT(static_cast<std::uint8_t>(channel) < air_ctrl::kChannelCount);
    m_node.register_driver(*this);
}
