#pragma once

#include "main.h"
#include "FreeRTOS.h"
#include "asserter.hpp"
#include "frame_parser.hpp"
#include "rtos_task.hpp"
#include "rtos_utility.hpp"
#include "task.h"
#include "uart_port_dma.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <tuple>

namespace imu_detail {

struct Data {
    static constexpr uint32_t kDataExpirationTicks = rtos::ms_to_ticks(50);

    float raw_gyro_z{0.0f}; // 校准前的 Z 轴角速度，单位 rad/s。
    float gyro_z{0.0f};     // 传感器校准后的 Z 轴角速度，单位 rad/s。
    float yaw_rad{0.0f};    // 传感器输出的单圈航向角，范围 [-π, π)，单位 rad。
    uint16_t version{0};    // 0x53 帧携带的 16 位版本号。
    uint32_t gyro_received_at_tick{0}; // 0x52 帧校验通过时的本地 RTOS tick。
    uint32_t received_at_tick{0};      // 0x53 帧校验通过时的本地 RTOS tick。

    /// @brief 任一类数据超过 50 ms 未更新即视为过期。
    [[nodiscard]] bool is_expired() const {
        const auto now = rtos::now_tick();
        return now - gyro_received_at_tick > kDataExpirationTicks ||
               now - received_at_tick > kDataExpirationTicks;
    }
};

using CheckedRegion = frame::RegionTag<0>;

// HWT101 的 11 字节帧：校验范围包含帧头、类型和四个数据字。
template <uint8_t Type>
using DataFrame = frame::Frame<
    frame::Begin<CheckedRegion>,
    frame::Header<0x55, Type>,
    frame::Field<int16_t>, frame::Field<int16_t>,
    frame::Field<int16_t>, frame::Field<uint16_t>,
    frame::End<CheckedRegion>,
    frame::Crc<CheckedRegion, frame::CrcType::Sum8>
>;

using GyroFrame = DataFrame<0x52>;
using AngleFrame = DataFrame<0x53>;
static_assert(GyroFrame::size() == 11 && AngleFrame::size() == 11);

// 协议量程分别为 ±2000 °/s、±180°，对外统一使用弧度。
inline constexpr float kGyroScale = 2000.0f / 32768.0f * std::numbers::pi_v<float> / 180.0f;
inline constexpr float kYawScale = std::numbers::pi_v<float> / 32768.0f;

} // namespace imu_detail

/// @brief 通过 DMA 串口接收 HWT101 的角速度和航向角。
/// @attention Imu 工作需要独占串口，禁止共享。
class Imu {
public:
    using Data = imu_detail::Data;
    using Port = UartPortDma<0, 128, 128 * 2>;

    /// @brief 绑定与 HWT101 通信的 DMA 串口实例。
    explicit Imu(Port& port) : m_uart_port(port) {}

    Imu(const Imu&) = delete;
    Imu& operator=(const Imu&) = delete;

    /// @brief 在 RTOS 资源和串口初始化后启动接收；成功返回 true，失败可重试。
    bool init() {
        if (m_initialized && m_uart_port.is_receiving()) return true;
        RUNTIME_ASSERT(m_uart_port.handle().Init.BaudRate == 115200);
        return reset() == HAL_OK;
    }

    /// @brief 清空接收状态并重启 DMA；重新收到两类有效帧后才提供数据。
    HAL_StatusTypeDef reset() {
        m_initialized = false;
        taskENTER_CRITICAL();
        m_latest_data.reset();
        taskEXIT_CRITICAL();
        m_parser.reset();
        m_data_buffer = {};
        m_has_gyro = false;
        m_has_yaw = false;
        const auto status = m_uart_port.restart_receive_to_idle_dma();
        m_initialized = status == HAL_OK;
        return status;
    }

    /// @brief 在接收任务中读取并解析字节流，UART 错误由串口中断回调恢复。
    void periodic_without_delay() {
        std::array<uint8_t, 64> buffer{};
        const auto length = m_uart_port.m_rx_stream_buffer.receive_to(buffer, 10);
        if (m_uart_port.is_receiving()) {
            m_parser.feed_and_parse(std::span{buffer}.first(length));
        }
    }

    /// @brief 获取最新快照；两类帧尚未收齐或任一类数据过期时返回空。
    [[nodiscard]] std::optional<Data> get_latest_data() {
        std::optional<Data> data;
        taskENTER_CRITICAL();
        data = m_latest_data;
        taskEXIT_CRITICAL();
        if (!data || data->is_expired()) return std::nullopt;
        return data;
    }

private:
    bool m_initialized{false}; // 仅由接收任务更新，记录 init/reset 的结果。
    std::optional<Data> m_latest_data; // 向外部展示的数据
    Data m_data_buffer{};              // 帧解析后把数据暂时填在这里
    std::size_t m_total_received{0}; // 校验通过的 0x52、0x53 帧总数，reset 时保留。
    bool m_has_gyro{false};
    bool m_has_yaw{false};
    Port& m_uart_port;

    void publish_data() {
        if (m_has_gyro && m_has_yaw) {
            taskENTER_CRITICAL();
            m_latest_data = m_data_buffer;
            taskEXIT_CRITICAL();
        }
    }

    using Parser = frame::FrameParser<imu_detail::GyroFrame, imu_detail::AngleFrame>;
    Parser m_parser{
        {
            [](Parser& parser, const imu_detail::GyroFrame::DataTuple& values) {
                // 回调发生在接收任务中；DATA2 为原始 Z 轴角速度，并非 Y 轴数据。
                auto& imu = *static_cast<Imu*>(parser.m_callback_context);
                imu.m_data_buffer.raw_gyro_z = std::get<1>(values) * imu_detail::kGyroScale;
                imu.m_data_buffer.gyro_z = std::get<2>(values) * imu_detail::kGyroScale;
                imu.m_data_buffer.gyro_received_at_tick = rtos::now_tick();
                imu.m_has_gyro = true;
                imu.m_total_received += 1;
                imu.publish_data();
            },
            [](Parser& parser, const imu_detail::AngleFrame::DataTuple& values) {
                auto& imu = *static_cast<Imu*>(parser.m_callback_context);
                imu.m_data_buffer.yaw_rad = std::get<2>(values) * imu_detail::kYawScale;
                imu.m_data_buffer.version = std::get<3>(values);
                imu.m_data_buffer.received_at_tick = rtos::now_tick();
                imu.m_has_yaw = true;
                imu.m_total_received += 1;
                imu.publish_data();
            }
        }, this
    };
};
