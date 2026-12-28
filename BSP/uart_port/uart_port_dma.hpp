#pragma once

#include "asserter.hpp"
#include "memory_map.h"
#include "rtos_stream_buffer.hpp"
#include "rtos_utility.hpp"
#include "uart_port.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

/**
 * @brief DMA 串口
 *
 * @tparam TxBufferSize 发送缓冲区大小
 * @tparam RxBufferSize 接收缓冲区大小
 * @tparam RxStreamBufferSize 接收流缓冲区容量，单位字节，把接收到的数据放到流缓冲区里，
 *         方便在 RTOS 任务里读取；
 *         设置为 0 时不启用，此时对应流缓冲区不会被创建
 *
 * @attention 请在静态存储期的实例定义处加 DMA_BUFFER_BSS(id)，每个实例使用全项目唯一的 ID。
 * @attention 接收流缓冲区涉及 RTOS API，应该在 RTOS 内核启动后再开始接收
 */
template <
    std::uint16_t TxBufferSize = 0,
    std::uint16_t RxBufferSize = 0,
    std::uint16_t RxStreamBufferSize = 0
>
class UartPortDma : public UartPort {
public:
    alignas(32) std::array<std::uint8_t, TxBufferSize> m_tx_buffer;
    alignas(32) std::array<std::uint8_t, RxBufferSize> m_rx_buffer;

    explicit UartPortDma(
        UART_HandleTypeDef& huart,
        Callbacks callbacks
    ) : UartPort(huart, callbacks) {}

    /// @brief 启动循环 DMA 接收，支持任务和中断上下文。
    HAL_StatusTypeDef start_receive_to_idle_dma() {
        RUNTIME_ASSERT(RxBufferSize > 0);
        RUNTIME_ASSERT(m_uart_handle.hdmarx != nullptr);
        // 接收 DMA 应该设置为 CIRCULAR 模式
        RUNTIME_ASSERT(m_uart_handle.hdmarx->Init.Mode == DMA_CIRCULAR);

        // 启动完成前禁止错误中断抢占，避免接收已停止后又开启 IDLE 中断。
        const rtos::CriticalSection critical_section;
        if (m_uart_handle.RxState != HAL_UART_STATE_READY) return HAL_BUSY;

        m_last_rx_buffer_pos = 0;
        return HAL_UARTEx_ReceiveToIdle_DMA(
            &m_uart_handle,
            m_rx_buffer.data(),
            static_cast<std::uint16_t>(m_rx_buffer.size())
        );
    }

    /// @brief 在接收任务中中止循环 DMA，丢弃旧字节并重新启动接收。
    HAL_StatusTypeDef restart_receive_to_idle_dma() {
        const auto status = abort_all_receive();
        if (status != HAL_OK) return status;

        if constexpr (IsRxStreamBufferEnabled::value) {
            m_rx_stream_buffer.reset();
        }
        return start_receive_to_idle_dma();
    }

    HAL_StatusTypeDef start_transmit_dma(std::span<const std::uint8_t> msg){
        RUNTIME_ASSERT(TxBufferSize > 0);
        RUNTIME_ASSERT(m_uart_handle.hdmatx != nullptr);
        // 发送 DMA 应该设置为 NORMAL 模式
        RUNTIME_ASSERT(m_uart_handle.hdmatx->Init.Mode == DMA_NORMAL);

        if (msg.size() > TxBufferSize) return HAL_ERROR;

        // 避免错误回调在发送准备或 HAL 启动期间释放发送锁。
        const rtos::CriticalSection critical_section;
        if (!try_acquire_tx_lock()) return HAL_BUSY;

        std::ranges::copy(msg, m_tx_buffer.begin());

        auto result = HAL_UART_Transmit_DMA(
            &m_uart_handle,
            static_cast<const std::uint8_t*>(m_tx_buffer.data()),
            static_cast<std::uint16_t>(msg.size())
        );
        if (result != HAL_OK) release_tx_lock();
        return result;
    }

public:
    // RxStreamBufferSize == 0 时不创建流缓冲区
    struct RxStreamBufferDisabled {}; // 没有开启缓冲区时的占位类型

    // 只要满足条件，RxStreamBuffer 的类型就是 rtos::StreamBuffer<>
    // 如果条件不满足，它的类型就是上面声明的无用展位类型
    // 这样做能够在编译期决定 m_rx_stream_buffer 的类型
    using RxStreamBuffer = std::conditional_t<
        (RxStreamBufferSize > 0),
        rtos::StreamBuffer<RxStreamBufferSize>,
        RxStreamBufferDisabled
    >;
    using IsRxStreamBufferEnabled = std::bool_constant<(RxStreamBufferSize > 0)>;

    // 每个端口实例拥有自己的接收流缓冲区。
    alignas(8) RxStreamBuffer m_rx_stream_buffer;
    alignas(std::atomic_ref<std::size_t>::required_alignment)
    std::size_t m_rx_stream_dropped_bytes{0};

    /**
     * @brief 阻塞等待数据块，直到有数据可读
     *
     * @param output_buffer 输出缓冲区
     * @return std::size_t 本次接收的字节数
     *
     * @attention 如果没有启用接收流缓冲区，这个函数会直接返回 0
     */
    std::size_t block_for_received_chunk(std::span<std::uint8_t> output_buffer) {
        if constexpr (IsRxStreamBufferEnabled::value) {
            // tip: 下面这行代码是能通过编译，且功能正常的
            // 但是编辑的时候，语法分析服务器 clangd 会崩溃，也许是 clangd 的 bug
            // 不会影响烧录，也不会影响板子运行
            return m_rx_stream_buffer.receive_to(output_buffer, rtos::wait_forever);
        } else {
            return 0;
        }
    }

protected:
    std::uint16_t m_last_rx_buffer_pos{0};

    void handle_error(std::uint32_t error) override {
        if (error == HAL_UART_ERROR_NONE) return;

        release_tx_lock();
        (void)HAL_UART_DMAStop(&m_uart_handle);
        __HAL_UART_CLEAR_PEFLAG(&m_uart_handle);
        __HAL_UART_CLEAR_FEFLAG(&m_uart_handle);
        __HAL_UART_CLEAR_NEFLAG(&m_uart_handle);
        __HAL_UART_CLEAR_OREFLAG(&m_uart_handle);
        __HAL_UART_CLEAR_IDLEFLAG(&m_uart_handle);
        m_uart_handle.ErrorCode = HAL_UART_ERROR_NONE;

        m_last_rx_buffer_pos = 0;
        if constexpr (RxBufferSize > 0) {
            (void)start_receive_to_idle_dma();
        }
    }

    // 处理 receive_to_idle 事件产生的新增数据块
    // 这里的 size 实际上表示 DMA 写到了缓冲区的哪个位置
    void handle_receive_to_idle_chunk(std::uint16_t size) override {
        RUNTIME_ASSERT(size > 0 && size <= RxBufferSize);

        const auto new_pos = size;
        const auto last_pos = m_last_rx_buffer_pos;
        const auto callback = m_callbacks.on_receive_to_idle_chunk;

        if (new_pos == last_pos) return;
        m_last_rx_buffer_pos = new_pos;

        // 只复制实际收到的字节，空间不足时保留已写入的前缀
        const auto send_chunk = [&](std::span<const std::uint8_t> chunk_span) {
            if constexpr (IsRxStreamBufferEnabled::value) {
                const auto sent = m_rx_stream_buffer.send(chunk_span);
                if (sent < chunk_span.size()) {
                    std::atomic_ref{m_rx_stream_dropped_bytes}.fetch_add(
                        chunk_span.size() - sent,
                        std::memory_order_relaxed
                    );
                }
            }
        };

        if (new_pos > last_pos) {
            // 数据没有回绕，正常处理
            auto chunk_span = std::span<const std::uint8_t>(
                m_rx_buffer.begin() + last_pos,
                new_pos - last_pos
            );
            send_chunk(chunk_span);
            if (callback) { callback(*this, chunk_span); }
        } else {
            // 发生了回绕，分成头尾两段
            if (last_pos < RxBufferSize) {
                auto tail_chunk_span = std::span<const std::uint8_t>(
                    m_rx_buffer.begin() + last_pos,
                    m_rx_buffer.size() - last_pos
                );
                send_chunk(tail_chunk_span);
                if (callback) { callback(*this, tail_chunk_span); }
            }
            if (new_pos > 0) {
                auto head_chunk_span = std::span<const std::uint8_t>(
                    m_rx_buffer.begin(),
                    new_pos
                );
                send_chunk(head_chunk_span);
                if (callback) { callback(*this, head_chunk_span); }
            }
        }
    }

};
