#include "asserter.hpp"
#include "uart_port.hpp"
#include "uart_port_manager.hpp"

#include "main.h"

UartPort::UartPort(
    UART_HandleTypeDef& huart,
    Callbacks callbacks
) : m_uart_handle(huart),
m_callbacks(callbacks) {
    auto registered = UartPortManager::register_port(*this);
    RUNTIME_ASSERT(registered); // 这里断言失败说明注册失败了
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
    UartPortManager::hal_on_tx_complete(huart);
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
    UartPortManager::hal_on_rx_complete(huart);
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
    UartPortManager::hal_on_rx_event(huart, HAL_UARTEx_GetRxEventType(huart), Size);
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
    UartPortManager::hal_on_error(huart, HAL_UART_GetError(huart));
}
