#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

/// @brief 旧 R3 的独立 CAN 编码器。保留原安装比例和五圈偏置，禁止自动写零或改地址。
struct TravelEncoder {
    static constexpr float kCountsPerTurn = 4096;
    static constexpr float kZeroTurns = 5;
    static constexpr float kPitchM = 0.175f;
    static constexpr float kRatio = 2.3333f;
    static constexpr std::uint32_t kTimeoutMs = 40;

    float travel_m{};
    std::uint32_t count{};
    std::uint32_t last_ms{};
    bool received{};

    /// @brief 仅接收含完整位置字段的反馈。CAN 标准 ID 由 CanDevice 过滤。
    bool update(std::span<const std::uint8_t> bytes, std::uint32_t now) {
        if (bytes.size() < 7 || bytes.size() > 8) return false;
        // 字节 3～6 是小端无符号计数。保留原车的运算顺序和单精度舍入。
        count = 0;
        for (std::size_t i = 6; i >= 3; --i)
            count = (count << 8) | bytes[i];
        const float turns = static_cast<float>(count) / kCountsPerTurn - kZeroTurns;
        travel_m = turns * kPitchM / kRatio;
        received = true;
        last_ms = now;
        return true;
    }

    [[nodiscard]] bool online(std::uint32_t now) const {
        return received && now - last_ms < kTimeoutMs;
    }
};
