#pragma once

#include "uart_port.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>

template <
    std::uint16_t TxBufferSize = 0,
    std::uint16_t RxBufferSize = 0
>
class UartPortIt : public UartPort {
public:
    std::array<std::uint8_t, TxBufferSize> m_tx_buffer;
    std::array<std::uint8_t, RxBufferSize> m_rx_buffer;

    explicit UartPortIt(
        UART_HandleTypeDef& huart,
        Callbacks callbacks
    ) : UartPort(huart, callbacks) {}

    HAL_StatusTypeDef start_receive_it(std::uint16_t size) {
        if (size > RxBufferSize) return HAL_ERROR;

        auto result = HAL_UART_Receive_IT(
            &m_uart_handle,
            m_rx_buffer.data(),
            size
        );
        return result;
    }

    HAL_StatusTypeDef start_transmit_it(std::span<const std::uint8_t> msg) {
        if (msg.size() > TxBufferSize) return HAL_ERROR;

        if (!try_acquire_tx_lock()) return HAL_BUSY;

        std::ranges::copy(msg, m_tx_buffer.begin());

        auto result = HAL_UART_Transmit_IT(
            &m_uart_handle,
            static_cast<const std::uint8_t*>(m_tx_buffer.data()),
            static_cast<std::uint16_t>(msg.size())
        );
        if (result != HAL_OK) release_tx_lock();
        return result;
    }
};
