#pragma once

#include "main.h"

#include <atomic>
#include <cstdint>
#include <span>

class UartPortManager;
class UartPort {
    friend class UartPortManager;

public:
    // 根据官方文档，ReceiveToIdleEvent 是 ReceiveToIdle 专用的 API
    // 在 DMA Circular 模式下，ReceiveToIdle_DMA 不会因为 IDLE 事件而停止接收
    enum class ReceiveToIdleEvent : std::uint8_t {
        TransferComplete  = 0U,  // 对应 TC 事件，本轮传输完成
        HalfTransfer      = 1U,  // 对应 HT 事件，本轮传输过半
        IdleLine          = 2U  // 对应 IDLE 事件，串口接收线进入空闲状态
    };

    struct Callbacks {
        void (*on_transmit_complete)(UartPort&){nullptr};
        void (*on_receive_complete)(UartPort&){nullptr};
        /**
        * 对应 start_receive_to_idle_dma
        */
        void (*on_receive_to_idle_event)(
            UartPort&,
            ReceiveToIdleEvent,
            std::uint16_t
        ){nullptr};

        /**
        * 对应 start_receive_to_idle_dma
        *
        * - 有新的数据时就会触发
        * - 一次接收事件可能触发多次
        */
        void (*on_receive_to_idle_chunk)(UartPort&, std::span<const std::uint8_t>){nullptr};

        using ErrorCode = std::uint32_t;
        void (*on_error)(UartPort&, ErrorCode){nullptr};
    };

protected:
    UART_HandleTypeDef& m_uart_handle;

public:
    // 在启动收发前配置，不可与回调执行并发修改。
    Callbacks m_callbacks;
    void* m_callback_context{nullptr}; // 所有回调共享的上下文，不管理其生命周期。

protected:
    alignas(std::atomic_ref<bool>::required_alignment) bool m_tx_locked{false};
    alignas(std::atomic_ref<std::uint32_t>::required_alignment) std::uint32_t m_tx_complete_count{0};
    alignas(std::atomic_ref<std::uint32_t>::required_alignment) std::uint32_t m_error_count{0};

    /// @brief 尝试获取发送锁，不等待。
    [[nodiscard]] bool try_acquire_tx_lock() noexcept {
        bool expected = false;
        return std::atomic_ref{m_tx_locked}.compare_exchange_strong(
            expected, true, std::memory_order_acquire, std::memory_order_relaxed
        );
    }

    /// @brief 释放发送锁。
    void release_tx_lock() noexcept {
        std::atomic_ref{m_tx_locked}.store(false, std::memory_order_release);
    }

    virtual void handle_receive_to_idle_chunk(std::uint16_t) {};

    virtual void handle_error(std::uint32_t) {
        if (m_uart_handle.gState == HAL_UART_STATE_READY) release_tx_lock();
    }

public:
    explicit UartPort(UART_HandleTypeDef& huart, Callbacks callbacks);
    // 构造函数在 uart_port.cpp 中实现，避免与管理器循环包含。

    UartPort(const UartPort&) = delete;
    UartPort& operator=(const UartPort&) = delete;
    UartPort(UartPort&&) = delete;
    UartPort& operator=(UartPort&&) = delete;

    /// @brief 获取所绑定的 HAL 句柄，不转移所有权。
    [[nodiscard]] UART_HandleTypeDef& handle() noexcept { return m_uart_handle; }

    /// @brief 查询 UART 是否正在发送或正在准备异步发送。
    /// @note 正常 DMA 发送在 UART TC 回调后才结束。
    [[nodiscard]] bool is_transmitting() const noexcept {
        const auto state = HAL_UART_GetState(&m_uart_handle);
        return state == HAL_UART_STATE_BUSY_TX ||
               state == HAL_UART_STATE_BUSY_TX_RX ||
               std::atomic_ref<const bool>{m_tx_locked}.load(std::memory_order_acquire);
    }

    /// @brief 查询 HAL 当前是否正在接收。
    [[nodiscard]] bool is_receiving() const noexcept {
        return m_uart_handle.RxState == HAL_UART_STATE_BUSY_RX;
    }

    /// @brief 查询 HAL 当前是否报告 UART 收发错误。
    [[nodiscard]] bool is_in_error() const noexcept {
        return HAL_UART_GetError(&m_uart_handle) != HAL_UART_ERROR_NONE;
    }

    /// @brief 获取已完成的异步发送次数，允许 uint32_t 自然回绕。
    [[nodiscard]] std::uint32_t transmit_complete_count() const noexcept {
        return std::atomic_ref<const std::uint32_t>{m_tx_complete_count}.load(std::memory_order_acquire);
    }

    /// @brief 获取 UART 错误回调次数，包含收发错误，允许 uint32_t 自然回绕。
    [[nodiscard]] std::uint32_t error_count() const noexcept {
        return std::atomic_ref<const std::uint32_t>{m_error_count}.load(std::memory_order_acquire);
    }

    /** @brief 同步接收数据；耗时操作，不要在中断里调用 */
    HAL_StatusTypeDef receive(std::span<std::uint8_t> buffer, std::uint32_t timeout) {
        // TODO: 转换为 uint16_t 前检查长度，拒绝超过 UINT16_MAX 的输入，避免截断。
        auto result = HAL_UART_Receive(
            &m_uart_handle,
            static_cast<std::uint8_t*>(buffer.data()),
            static_cast<std::uint16_t>(buffer.size()),
            timeout
        );
        return result;
    }

    /** @brief 同步发送数据；耗时操作，不要在中断里调用 */
    HAL_StatusTypeDef transmit(std::span<const std::uint8_t> msg, std::uint32_t timeout) {
        // TODO: 转换为 uint16_t 前检查长度，拒绝超过 UINT16_MAX 的输入，避免截断。
        auto result = HAL_UART_Transmit(
            &m_uart_handle,
            static_cast<const std::uint8_t*>(msg.data()),
            static_cast<std::uint16_t>(msg.size()),
            timeout
        );
        return result;
    }

    /** @brief 同步终止当前 IT 或 DMA 接收；耗时操作，不要在中断里调用 */
    HAL_StatusTypeDef abort_all_receive() {
        return HAL_UART_AbortReceive(&m_uart_handle);
    }

    /** @brief 同步终止当前 IT 或 DMA 发送；耗时操作，不要在中断里调用 */
    HAL_StatusTypeDef abort_all_transmit() {
        const auto result = HAL_UART_AbortTransmit(&m_uart_handle);
        if (result == HAL_OK) release_tx_lock();
        return result;
    }
};
