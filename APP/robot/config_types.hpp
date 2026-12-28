#pragma once

#include "air_ctrl_feedback.hpp"
#include "host_comm_protocol.hpp"
#include "vesc_protocol.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

namespace r3 {

inline constexpr std::uint32_t kLimitDebounceMs = 40;
inline constexpr std::uint32_t kAirAckMs = 40;

/// @brief 用丝印编号表示气路。{0,0} 表示没有该路，禁止把引脚号直接当成位号。
struct AirLine {
    std::uint8_t channel{};
    std::uint8_t out{};

    [[nodiscard]] constexpr bool valid() const {
        if (!channel) return out == 0;
        return channel <= air_ctrl::kChannelCount && (out == 1 || out == 2);
    }

    [[nodiscard]] constexpr std::uint16_t bit() const {
        if (!valid() || !channel) return 0;
        const auto bits = air_ctrl::channel_bits(channel - 1);
        return out == 1 ? bits.out1 : bits.out2;
    }
};

struct AirMap {
    std::uint8_t node{1};
    AirLine claw_valve;
    AirLine push_valve;
    AirLine claw_pump;
    AirLine push_pump;

    [[nodiscard]] constexpr std::uint16_t mask() const {
        return claw_valve.bit() | push_valve.bit() | claw_pump.bit() | push_pump.bit();
    }

    /// @brief 允许两路共用同一个泵，阀与其他负载必须独立。
    [[nodiscard]] constexpr bool valid() const {
        if (node < 1 || node > 8 || !claw_pump.valid() || !push_pump.valid()) return false;
        const auto claw = claw_valve.bit();
        const auto push = push_valve.bit();
        if (!claw || !push || claw == push) return false;
        const auto pumps = claw_pump.bit() | push_pump.bit();
        return ((claw | push) & pumps) == 0;
    }

    /// @brief 机构采用得电张爪、得电推出，安全态全断。共源泵按逻辑或合并。
    [[nodiscard]] constexpr std::uint16_t demand(bool open, bool push) const {
        const auto claw = open ? (claw_valve.bit() | claw_pump.bit()) : 0;
        const auto pusher = push ? (push_valve.bit() | push_pump.bit()) : 0;
        return static_cast<std::uint16_t>(claw | pusher);
    }
};

/// @brief 正反向只允许 ±1。未使能输出时，反馈换算仍依赖方向和减速比。
[[nodiscard]] constexpr bool valid_sign(int sign) {
    return sign == 1 || sign == -1;
}

struct DriveConfig {
    float radius_m{};                  // 轮子有效半径
    float arm_m{};                     // 底盘中心到轮心，三轮等距且切向安装
    std::array<int, 3> sign{1, 1, 1};  // 前、左、右
    float reduction{3591.0f / 187.0f}; // M3508 原装减速箱，输出轴直连轮子
    float max_wheel_rpm{};
    float kp{};                  // mA / (rad/s)
    float ki{};                  // mA / rad
    float current_limit_ma{};    // 每台 C620 的限流值
    float max_translation{0.5f}; // m/s
    float max_rotation{0.8f};    // rad/s

    /// @brief C620 驱动已经除过减速比，这里只换单位和安装方向。
    [[nodiscard]] constexpr float wheel_rpm(std::size_t i, float rad_s) const {
        return static_cast<float>(sign[i]) * rad_s * (30.0f / std::numbers::pi_v<float>);
    }

    /// @brief 将车体约定的轮速换到电机输出轴方向，供速度环使用。
    [[nodiscard]] constexpr float motor_rad_s(std::size_t i, float rpm) const {
        return static_cast<float>(sign[i]) * rpm * (std::numbers::pi_v<float> / 30.0f);
    }

    [[nodiscard]] constexpr bool valid(bool enabled) const {
        for (int direction : sign) {
            if (!valid_sign(direction)) return false;
        }
        if (!std::isfinite(reduction) || reduction <= 0) return false;
        if (!(current_limit_ma >= 0 && current_limit_ma <= 20'000)) return false;
        if (!enabled) return true;
        constexpr auto positive = [](float x) { return std::isfinite(x) && x > 0; };
        return positive(radius_m) && positive(arm_m) && positive(max_wheel_rpm) &&
               positive(max_translation) && positive(max_rotation) && positive(kp) &&
               std::isfinite(ki) && ki >= 0 && current_limit_ma > 0;
    }
};

struct ReachConfig {
    float reduction{55.4248f};
    int sign{1}; // 统一定义正向为收回
    float speed_rad_s{};
    float travel_limit_rad{}; // 输出轴累计角度，超过则停机
    float kp{};               // mA / (rad/s)
    float current_limit_ma{};
    std::uint32_t timeout_ms{2500};
    std::uint32_t push_ms{200};
    std::uint32_t catch_ms{330};
    std::uint32_t gap_ms{1000};

    [[nodiscard]] constexpr bool valid(bool enabled) const {
        if (!valid_sign(sign) || !(reduction > 0)) return false;
        if (!enabled) return true;
        return speed_rad_s > 0 && travel_limit_rad > 0 && kp > 0 && current_limit_ma > 0 &&
               current_limit_ma <= 10'000 && timeout_ms > kLimitDebounceMs;
    }
};

struct LaunchConfig {
    std::array<int, 2> sign{1, 1};
    float pole_pairs{7};
    float reduction{1};
    float home_m{}; // 由独立 CAN 编码器读取
    float end_m{};
    float gate_tolerance_m{}; // 两端光电门的允许窗口
    float max_rpm{};          // 只填已验证上限
    float return_rpm{};       // 正幅值，回程时取负
    float max_pair_error_rpm{};
    float min_range_m{};
    float max_range_m{};
    std::uint16_t hoop_mm{2400};
    std::uint32_t outward_ms{1000};
    std::uint32_t return_ms{2000};
    std::uint32_t reverse_wait_ms{30};
    std::uint32_t stop_timeout_ms{300};
    float brake_ma{}; // 正常换向/结束制动，零表示零电流滑行

    [[nodiscard]] constexpr bool valid(bool enabled) const {
        for (int direction : sign) {
            if (!valid_sign(direction)) return false;
        }
        if (!(pole_pairs > 0 && reduction > 0)) return false;
        if (!enabled) return true;

        const bool distinct_gates = gate_tolerance_m > 0 && end_m - home_m > 2 * gate_tolerance_m;
        const bool speeds = max_rpm > 0 && max_rpm <= host_comm::kMaxLaunchRpm && return_rpm > 0 &&
                            return_rpm <= max_rpm && max_pair_error_rpm > 0;
        const bool target = min_range_m > 0 && min_range_m < max_range_m && hoop_mm > 0;
        const bool timing = outward_ms > 0 && return_ms > 0 && reverse_wait_ms > 0 &&
                            stop_timeout_ms > reverse_wait_ms;
        return distinct_gates && speeds && target && timing && brake_ma >= 0 &&
               brake_ma <= vesc::kMaxBrakeMa;
    }
};

struct Config {
    bool drive_enabled{};
    bool reach_enabled{};
    bool air_enabled{};
    bool launch_enabled{};
    bool air_checkout{}; // 独立气路点检，禁止同时使能任何电机
    bool inspect_air{};  // 只发 INFO/PING，需隔离负载
    bool fixed_rig{};    // 独立固定发射台，必须拆离底盘与伸缩机构
    AirMap air;
    DriveConfig drive;
    ReachConfig reach;
    LaunchConfig launch;

    /// @brief 与 v1 上行帧 power 对齐，表示编译许可。
    [[nodiscard]] constexpr std::uint8_t power_mask() const {
        return drive_enabled | (reach_enabled << 1) | (air_enabled << 2) | (launch_enabled << 3);
    }

    /// @brief 只读点检及禁用气路时，屏蔽全部 RS485 输出位。
    [[nodiscard]] constexpr std::uint16_t air_mask() const { return air_enabled ? air.mask() : 0; }

    [[nodiscard]] constexpr bool valid_modes() const {
        if (fixed_rig && (drive_enabled || reach_enabled || air_enabled)) return false;
        if (inspect_air && air_enabled) return false;
        if (air_checkout) return air_enabled && !drive_enabled && !reach_enabled && !launch_enabled;
        return true;
    }

    [[nodiscard]] constexpr bool valid_air() const {
        if (air.node < 1 || air.node > 8) return false;
        if (!air_enabled) return true;
        return air.valid() && reach.push_ms && reach.catch_ms && reach.gap_ms;
    }
};

/// @brief 离线回放也使用与固件相同的配置约束。
[[nodiscard]] constexpr bool valid_config(const Config& config) {
    return config.valid_modes() && config.valid_air() && config.drive.valid(config.drive_enabled) &&
           config.reach.valid(config.reach_enabled) && config.launch.valid(config.launch_enabled);
}

} // namespace r3
