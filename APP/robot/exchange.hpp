#pragma once

#include "rtos_utility.hpp"

namespace robot {

/// @brief 单写者的最新值快照。临界区中只做定长复制，网络、浮点运算和 DMA 都在区外。
template <class T> struct Snapshot {
    void publish(const T& value) {
        const rtos::CriticalSection guard;
        data = value;
    }

    [[nodiscard]] T read() const {
        const rtos::CriticalSection guard;
        return data;
    }

    T data{}; // Ozone 可直接展开
};

} // namespace robot
