#pragma once

#include <cstdint>

namespace air_ctrl {

inline constexpr unsigned kChannelCount = 5;
inline constexpr std::uint32_t kStatusTimeoutMs = 40;
inline constexpr std::uint32_t kInfoTimeoutMs = 500;

/// @brief 每个通道占两个相邻位。内部下标从 0 开始，CH1 对应 bit 0 和 bit 1。
struct ChannelBits {
    std::uint16_t out1;
    std::uint16_t out2;

    [[nodiscard]] constexpr std::uint16_t mask() const { return out1 | out2; }
};

[[nodiscard]] constexpr ChannelBits channel_bits(unsigned index) {
    if (index >= kChannelCount) return {};
    const auto shift = 2 * index;
    return {static_cast<std::uint16_t>(1U << shift), static_cast<std::uint16_t>(2U << shift)};
}

/// @brief 只反映节点的逻辑输出。气压、真空度和气缸到位需独立传感器。
struct Feedback {
    std::uint32_t status_ms{};
    std::uint32_t info_ms{};
    std::uint16_t actual{};
    std::uint16_t faults{};
    std::uint16_t timeout_ms{};
    std::uint16_t failsafe{};
    std::uint16_t pulse{};
    std::uint8_t interlock{};
    std::uint8_t state{0xff};
    bool has_info{};
    bool has_status{};

    /// @brief 只检查本车接管的输出位。历史超时仍上报，不作为当前故障。
    [[nodiscard]] bool ready(std::uint32_t now, std::uint16_t mask) const {
        constexpr std::uint16_t kPastTimeout = 0x0002;
        if (!has_status || now - status_ms >= kStatusTimeoutMs) return false;
        if (!has_info || now - info_ms >= kInfoTimeoutMs) return false;
        if (state != 0 || (faults & ~kPastTimeout)) return false;

        // 节点必须有看门狗，失联全关，阀与泵不受脉冲或通道互锁控制。
        if (timeout_ms < 20 || timeout_ms > 150) return false;
        if ((pulse | failsafe) & mask) return false;
        for (unsigned i = 0; i < kChannelCount; ++i) {
            if ((interlock & (1U << i)) && (mask & channel_bits(i).mask())) return false;
        }
        return true;
    }
};

} // namespace air_ctrl
