#pragma once

#include "frame_parser.hpp"
#include "rtos_queue.hpp"
#include "rtos_task.hpp"
#include "rtos_utility.hpp"
#include "uart_port_dma.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <tuple>

namespace remote_controller_detail {

inline constexpr uint16_t kChannelMin = 174;
inline constexpr uint16_t kChannelCenter = 992;
inline constexpr uint16_t kChannelMax = 1811;

struct Data {
    static constexpr uint32_t kDataExpirationTimeMs = 50;

    float right_stick_x{0.0f};
    float right_stick_y{0.0f};
    float left_stick_y{0.0f};
    float left_stick_x{0.0f};
    float se_button{0.0f};
    float sa_button{0.0f};
    float sb_switch{0.0f};
    float sc_switch{0.0f};
    float sd_button{0.0f};
    float s1_dial{0.0f};
    uint32_t received_at_tick{0};

    [[nodiscard]] bool is_expired() const {
        return rtos::now_tick() - received_at_tick > rtos::ms_to_ticks(kDataExpirationTimeMs);
    }
};

using CheckedRegion = frame::RegionTag<0>;
using Channel = frame::BitField<11, uint16_t>;
using ChannelsFrame = frame::Frame<
    frame::Header<0xC8, 0x18>,
    frame::Begin<CheckedRegion>,
    frame::Header<0x16>,
    Channel, Channel, Channel, Channel,
    Channel, Channel, Channel, Channel,
    Channel, Channel, Channel, Channel,
    Channel, Channel, Channel, Channel,
    frame::End<CheckedRegion>,
    frame::Crc<CheckedRegion, frame::CrcType::Crc8DvbS2>
>;

constexpr float normalize_channel(uint16_t raw) {
    const auto clamped = std::clamp(raw, kChannelMin, kChannelMax);
    return static_cast<float>(clamped - kChannelMin) / (kChannelMax - kChannelMin);
}

constexpr float normalize_stick(uint16_t raw) {
    const auto clamped = std::clamp(raw, kChannelMin, kChannelMax);
    const auto range = clamped < kChannelCenter
        ? kChannelCenter - kChannelMin
        : kChannelMax - kChannelCenter;
    return static_cast<float>(clamped - kChannelCenter) / range;
}

constexpr Data decode_channels(const ChannelsFrame::DataTuple& values, uint32_t received_at_tick) {
    return {
        .right_stick_x = normalize_stick(std::get<0>(values)),
        .right_stick_y = normalize_stick(std::get<1>(values)),
        .left_stick_y = normalize_stick(std::get<2>(values)),
        .left_stick_x = normalize_stick(std::get<3>(values)),
        .se_button = normalize_channel(std::get<4>(values)),
        .sa_button = normalize_channel(std::get<5>(values)),
        .sb_switch = normalize_channel(std::get<6>(values)),
        .sc_switch = normalize_channel(std::get<7>(values)),
        .sd_button = normalize_channel(std::get<8>(values)),
        .s1_dial = normalize_channel(std::get<9>(values)),
        .received_at_tick = received_at_tick
    };
}

} // namespace remote_controller_detail

/// @brief 通过独占的 DMA 串口接收 CRSF 遥控通道帧。
/// @note 串口应预先配置为 420000 baud、8N1，RX DMA 使用循环模式。
class RemoteController {
public:
    using Data = remote_controller_detail::Data;
    using Port = UartPortDma<128, 128, 128 * 2>;

    explicit RemoteController(Port& port) : m_uart_port(port) {}

    RemoteController(const RemoteController&) = delete;
    RemoteController& operator=(const RemoteController&) = delete;

    /// @brief 在 UART 和 RTOS 资源就绪后启动接收；成功返回 true，失败可重试。
    bool init() {
        if (m_initialized && m_uart_port.is_receiving()) return true;
        return reset() == HAL_OK;
    }

    /// @brief 重新启动串口接收，丢弃重置前的数据。
    HAL_StatusTypeDef reset() {
        m_initialized = false;
        (void)m_data_queue.get();
        m_parser.reset();
        const auto status = m_uart_port.restart_receive_to_idle_dma();
        m_initialized = status == HAL_OK;
        return status;
    }

    /// @brief 在接收任务中读取并解析字节流，UART 错误由串口中断回调恢复。
    void periodic_without_delay() {
        std::array<uint8_t, 64> buffer;
        const auto length = m_uart_port.m_rx_stream_buffer.receive_to(buffer, 10);
        if (m_uart_port.is_receiving()) {
            m_parser.feed_and_parse(std::span{buffer}.first(length));
        }
    }

    // 首帧到达前或最近一帧已过期时返回 nullopt。
    [[nodiscard]] std::optional<Data> get_latest_data() {
        const auto data = m_data_queue.peek();
        if (!data || data->is_expired()) return std::nullopt;
        return data;
    }

private:
    bool m_initialized{false}; // 仅由接收任务更新，记录 init/reset 的结果。
    Port& m_uart_port;
    size_t m_total_received{0};
    rtos::Queue<Data, 1> m_data_queue{};

    Data m_debug_data{}; // 仅供调试器监视用，获取数据请用 get_latest_data

    using ChannelsFrame = remote_controller_detail::ChannelsFrame;
    using Parser = frame::FrameParser<ChannelsFrame>;
    Parser m_parser{{
        [](Parser& parser, const ChannelsFrame::DataTuple& values) {
            auto& remote_controller = *static_cast<RemoteController*>(parser.m_callback_context);
            const auto data = remote_controller_detail::decode_channels(values, rtos::now_tick());
            remote_controller.m_data_queue.overwrite(data);
            remote_controller.m_debug_data = data;
            remote_controller.m_total_received += 1;
        }
    }, this};
};
