#pragma once

#include "uart_port.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>

class UartPortManager {
    friend class UartPort;

private:
    UartPortManager() = delete;

    inline static constexpr std::uint16_t MAX_UART_PORT = 12;
    inline static std::array<UartPort*, MAX_UART_PORT> m_port_ptr_list{};

    inline static bool register_port(UartPort& port) {
        // 寻找列表里有没有已绑定同一 huart 的实例
        auto already_exist = std::ranges::any_of(
            m_port_ptr_list,
            [&](UartPort* p) -> bool {
                return (p != nullptr) &&
                (&(port.m_uart_handle) == &(p->m_uart_handle));
            }
        );
        if (already_exist) return false;
        // 找空位
        auto empty_slot = std::ranges::find_if(
            m_port_ptr_list,
            [&](UartPort* slot) -> bool {
                return (slot == nullptr);
            }
        );
        if (empty_slot == m_port_ptr_list.end()) return false;

        *empty_slot = &port; // 把传入的port指针放到列表里
        return true;
    }

    inline static UartPort* find_uart_port_by_huart(UART_HandleTypeDef* huart) {
        auto port = std::ranges::find_if(
            m_port_ptr_list,
            [&](UartPort* p) -> bool {
                return (p != nullptr) &&
                (huart == &(p->m_uart_handle));
            }
        );
        if (port == m_port_ptr_list.end()) {
            return nullptr;
        } else {
            return *port;
        }
    }

public:
    /** 对接 HAL 的回调函数 */
    inline static void hal_on_tx_complete(UART_HandleTypeDef* huart) {
        auto port = find_uart_port_by_huart(huart);
        if (port == nullptr) return;

        std::atomic_ref{port->m_tx_complete_count}.fetch_add(1, std::memory_order_release);
        port->release_tx_lock(); // UART 最后一位发完后解除忙碌状态。

        auto callback = port->m_callbacks.on_transmit_complete;
        if (callback == nullptr) return;
        callback(*port);
    }

    inline static void hal_on_rx_complete(UART_HandleTypeDef* huart) {
        auto port = find_uart_port_by_huart(huart);
        if (port == nullptr) return;

        auto callback = port->m_callbacks.on_receive_complete;
        if (callback == nullptr) return;
        callback(*port);
    }

    inline static void hal_on_rx_event(UART_HandleTypeDef* huart, HAL_UART_RxEventTypeTypeDef event, std::uint16_t size) {
        auto port = find_uart_port_by_huart(huart);
        if (port == nullptr) return;

        // size = 缓冲区大小 - DMA 计数器
        // 有可能发生这么一种情况：
        // DMA 已经写满了，触发了 HT、TC 两个事件，但 CPU 刚处理到 HT 事件
        // 此时计数器重新装载，DMA 计数器 == 缓冲区大小
        // 这种条件下，HT 事件会用公式计算，算出 size = 0
        // 而 TC 事件会直接传 size = 缓冲区大小
        // （stm32h7xx_hal_uart.c:3750）
        // 下面就是过滤掉这种情况，转而由后续的 TC 或 IDLE 事件去处理
        if (event == HAL_UART_RXEVENT_HT && size == 0) {
            return;
        }

        port->handle_receive_to_idle_chunk(size);

        auto callback = port->m_callbacks.on_receive_to_idle_event;
        if (callback == nullptr) return;
        callback(*port, static_cast<UartPort::ReceiveToIdleEvent>(event), size);
    }

    inline static void hal_on_error(UART_HandleTypeDef* huart, std::uint32_t error) {
        auto port = find_uart_port_by_huart(huart);
        if (port == nullptr) return;

        std::atomic_ref{port->m_error_count}.fetch_add(1, std::memory_order_release);
        port->handle_error(error);

        auto callback = port->m_callbacks.on_error;
        if (callback == nullptr) return;
        callback(*port, error);
    }
};
