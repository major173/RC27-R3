#pragma once

#include "asserter.hpp"
#include "memory_map.h"
#include "rs485_device.hpp"
#include "rtos_queue.hpp"
#include "rtos_utility.hpp"
#include "stm32h7xx_hal_def.h"
#include "stm32h7xx_hal_uart.h"
#include "uart_port_dma.hpp"

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <span>

/// @brief RS-485 设备轮询、发送排队及回复分发。
/// @note 在 RTOS 资源初始化前构造；init() 启动 UART 接收。所有发送均须经由本总线。
///       入队可由多个任务调用，收发处理由同一通信任务调用。
///       UART、总线及已注册设备须持续存活，方向控制使用 UART 硬件 DE。
class Rs485Bus {
public:
    using Port = UartPortDma<128, 128, 128 * 2>;

    static constexpr std::size_t kMaxDevices = 16;
    static constexpr std::size_t kMaxFrameSize = 128;
    static constexpr std::size_t kTxQueueSize = 4;
    static constexpr std::uint32_t kResponseTimeoutMs = 1;
    static constexpr std::uint32_t kResponseIdleMs = 1;

    /// @brief 绑定现有 DMA 串口；DMA 配置、发送互斥及 RTOS 缓冲区由 UART/Queue 自身保证。
    explicit Rs485Bus(Port& port) noexcept
        : m_uart(port) {}

    Rs485Bus(const Rs485Bus&) = delete;
    Rs485Bus& operator=(const Rs485Bus&) = delete;
    Rs485Bus(Rs485Bus&&) = delete;
    Rs485Bus& operator=(Rs485Bus&&) = delete;

    /// @brief 启动 UART 接收，保留已注册设备并结束注册阶段。
    bool init() noexcept {
        if (m_initialized) return true;
        const auto result = m_uart.start_receive_to_idle_dma() == HAL_OK;
        m_initialized = result;
        return result;
    }

    /// @brief 设备构造时注册；同指针重复注册成功，拒绝空指针、表满及初始化后新增设备。
    [[nodiscard]] bool register_device(Rs485Device* device) {
        if (device == nullptr) return false;
        for (auto* existing : m_devices) {
            if (existing == device) return true;
        }
        if (m_initialized) return false;
        for (auto& slot : m_devices) {
            if (slot == nullptr) {
                slot = device;
                return true;
            }
        }
        return false;
    }

    /// @brief 按值复制一帧报文到发送队列；true 表示入队成功，参数无效或队列满返回 false。
    /// @param response_device 需要等待回复时指定已注册设备；nullptr 表示发送完成即可继续。
    /// @note 队列元素拥有字节数据，调用返回后无需保留 bytes。排队帧优先于周期轮询。
    [[nodiscard]] bool add_rs485_msg(std::span<const std::uint8_t> bytes,
                                     Rs485Device* response_device = nullptr) {
        if (bytes.empty() || bytes.size() > kMaxFrameSize) {
            return false;
        }
        if (response_device != nullptr &&
            std::find(m_devices.begin(), m_devices.end(), response_device) == m_devices.end()) {
            return false;
        }
        Pack pack{};
        std::copy(bytes.begin(), bytes.end(), pack.data.begin());
        pack.size = bytes.size();
        pack.response_device = response_device;
        return m_tx_queue.put(pack);
    }

    /// @brief 处理接收并在接收停止时重启 RX，再推进发送；队列为空时轮询设备。
    /// @return 本次成功提交一帧发送时返回 true，接收未就绪、等待、空闲或提交失败时返回 false。
    /// @note 由同一通信任务反复调用。设备命令和反馈的跨任务访问由调用方同步。
    bool periodic() {
        if (!process_rx()) return false;
        return process_tx();
    }

private:
    /// @brief 非阻塞读取接收字节；UART 错误由串口中断回调恢复。
    /// @note UART 流可能分片，协议解析由设备负责；无当前请求时丢弃输入。
    bool process_rx() {
        if (!m_uart.is_receiving()) return false;

        std::array<std::uint8_t, 64> bytes{};
        while (const auto size = m_uart.m_rx_stream_buffer.receive_to(bytes, 0)) {
            if (!m_uart.is_receiving()) return false;
            if (m_response_device == nullptr) continue;
            m_response_device->on_rx(std::span{bytes}.first(size));
            m_last_rx_ms = rtos::now_ms();
            m_state = State::ResponseReceived;
        }
        return m_uart.is_receiving();
    }

    /// @brief 推进回复等待并至多提交一帧；优先发送队首报文，队列为空时轮询设备。
    /// @return 成功提交发送时返回 true；仍在等待、回复超时、无帧可发或 HAL 提交失败时返回 false。
    /// @note UART TC 前不发送下一帧。指定回复设备时，收到字节后须等待接收静默，或等待回复超时。
    ///       回复超时从本任务观察到发送结束时开始。
    ///       HAL 提交失败保留队首，后续周期重试。
    [[nodiscard]] bool process_tx() {
        if (m_uart.is_transmitting()) return false;
        switch (m_state) {
        case State::Transmitting:
            if (m_response_device == nullptr) {
                m_state = State::Idle;
                break;
            }
            m_response_start_ms = rtos::now_ms();
            m_state = State::WaitingResponse;
            return false;
        case State::WaitingResponse:
            if (static_cast<std::uint32_t>(rtos::now_ms() - m_response_start_ms) <
                kResponseTimeoutMs) return false;
            m_response_device = nullptr;
            m_state = State::Idle;
            return false;
        case State::ResponseReceived:
            if (static_cast<std::uint32_t>(rtos::now_ms() - m_last_rx_ms) <
                kResponseIdleMs) return false;
            m_response_device = nullptr;
            m_state = State::Idle;
            break;
        case State::Idle:
            break;
        }

        const auto pack = m_tx_queue.peek();
        if (!pack) return poll_next_device();
        if (!start_request(std::span{pack->data}.first(pack->size), pack->response_device)) return false;
        (void)m_tx_queue.get(); // 只有这个通信任务消费队列，提交成功后才移除。
        return true;
    }

    bool poll_next_device() {
        // 注册从首槽开始连续填充，遇到空槽或表尾后从头轮询。
        if (m_next_device == m_devices.size() || m_devices[m_next_device] == nullptr) {
            m_next_device = 0;
        }
        auto* device = m_devices[m_next_device];
        if (device == nullptr) return false;

        std::array<std::uint8_t, kMaxFrameSize> frame;
        const auto output = std::span{frame};
        std::size_t size = 0;
        if (!device->build_tx(output, size) || size == 0 || size > output.size()) {
            // 跳过无法组帧的设备，避免其阻塞其他设备。
            ++m_next_device;
            return false;
        }
        if (!start_request(output.first(size), device)) return false;
        ++m_next_device;
        return true;
    }

    bool start_request(std::span<const std::uint8_t> frame, Rs485Device* response_device) {
        if (m_uart.start_transmit_dma(frame) != HAL_OK) return false;
        m_response_device = response_device;
        m_state = State::Transmitting;
        return true;
    }

    enum class State {
        Idle,             // 可以提交下一帧。
        Transmitting,     // 已提交 UART，尚未开始回复计时。
        WaitingResponse,  // UART 发送结束，等待回复或超时。
        ResponseReceived, // 收到接收字节，等待 UART TC 和接收静默。
    };

    struct Pack {
        std::array<std::uint8_t, kMaxFrameSize> data;
        std::size_t size;
        Rs485Device* response_device;

        Pack() noexcept : data{}, size{0}, response_device{nullptr} {}
    };

    Port& m_uart;
    std::array<Rs485Device*, kMaxDevices> m_devices{};
    std::size_t m_next_device{0};
    bool m_initialized{false};
    rtos::Queue<Pack, kTxQueueSize> m_tx_queue;

    Rs485Device* m_response_device{nullptr};
    State m_state{State::Idle};
    std::uint32_t m_response_start_ms{0};
    std::uint32_t m_last_rx_ms{0};
};
