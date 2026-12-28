#pragma once

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace vesc {

inline constexpr std::uint32_t kSetCurrent = 0x100;
inline constexpr std::uint32_t kSetBrake = 0x200;
inline constexpr std::uint32_t kSetRpm = 0x300;
inline constexpr float kMaxBrakeMa = 70'000;
inline constexpr float kMaxErpm = 1'000'000;

struct Feedback {
    float rpm{};
    float current_a{};
};

struct Command {
    std::uint32_t id{};
    std::array<std::uint8_t, 8> data{};
};

/// @brief VESC STATUS，扩展帧 0x900 | id，电转速与电流均为有符号大端数。
[[nodiscard]] inline std::optional<Feedback> decode(std::span<const std::uint8_t> data,
                                                    float scale) {
    if (data.size() != 8 || !std::isfinite(scale) || !scale) return {};
    std::uint32_t erpm = 0;
    for (std::size_t i = 0; i < sizeof(erpm); ++i)
        erpm = (erpm << 8) | data[i];
    const auto current = static_cast<std::uint16_t>((data[4] << 8) | data[5]);
    const auto signed_erpm = std::bit_cast<std::int32_t>(erpm);
    return Feedback{static_cast<float>(signed_erpm) / scale,
                    std::bit_cast<std::int16_t>(current) * 0.1f};
}

/// @brief 非零转速用 SET_RPM。零速仅在明确配置时请求制动，失能时发零电流。
[[nodiscard]] inline Command encode(std::uint8_t id, float rpm, float scale, float brake_ma = 0) {
    const float erpm = rpm * scale;
    Command result{kSetCurrent | id};
    std::uint32_t value = 0;
    if (std::isfinite(erpm) && std::abs(erpm) >= 1 && std::abs(erpm) <= kMaxErpm) {
        result.id = kSetRpm | id;
        value = static_cast<std::uint32_t>(static_cast<std::int32_t>(erpm));
    } else if (rpm == 0 && brake_ma >= 1 && brake_ma <= kMaxBrakeMa) {
        result.id = kSetBrake | id;
        value = static_cast<std::uint32_t>(brake_ma);
    }
    // 大端序，低字节从第 4 个字节开始倒序写入。
    for (std::size_t i = sizeof(value); i > 0; --i) {
        result.data[i - 1] = static_cast<std::uint8_t>(value);
        value >>= 8;
    }
    return result;
}

} // namespace vesc
