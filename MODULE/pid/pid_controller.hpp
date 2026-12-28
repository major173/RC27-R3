#pragma once

#include "bsp_dwt.hpp"
#include "memory_map.h"
#include "viewer.hpp"
#include "FreeRTOS.h"
#include "task.h"

#include <algorithm>
#include <atomic>
#include <bitset>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>

namespace {
static constexpr auto kRelaxed = std::memory_order::relaxed;
}

class PidController {
public:
    /**
     * @brief PID 控制器功能选项。
     *
     * 每个枚举值对应 Config::improvement 中的一个 bit，用于按需启用不同的
     * PID 算法、输出模式或辅助处理逻辑。
     */
    enum Improvement : std::size_t {
        increment_of_out = 0U,         // 使用增量式输出计算
        trapezoid_integral,            // 使用梯形积分计算积分项
        changing_integration_rate,     // 根据误差大小动态调整积分速率
        derivative_on_measurement,     // 基于测量值变化计算微分项，降低参考值突变带来的微分冲击
        derivative_filter,             // 对微分项进行低通滤波
        integral_limit,                // 对积分项进行限幅并抑制积分饱和
        output_filter,                 // 对最终输出进行低通滤波
        error_handle,                  // 启用 PID 错误检测与处理
        deadband_zero_output,          // 死区内输出为零，仅保留积分累计值；优先级高于 deadband_zero_error
        deadband_hold_output,          // 死区内保持上一帧输出和积分累计值，死区策略中优先级最高
        deadband_zero_error,           // 死区内将误差置零，继续计算 PID 和前馈
        improvement_count,  // 用来标识枚举总数的标志
    };

    /**
     * @brief 组合 PID 改进功能。
     * @param improvements 要启用的功能选项。
     * @return 选项位集合，空列表表示全部关闭。
     */
    [[nodiscard]] static constexpr std::bitset<improvement_count> make_improvements(
        std::initializer_list<Improvement> improvements) {
        std::bitset<improvement_count> result{};
        for (const auto improvement : improvements) {
            result.set(improvement);
        }
        return result;
    }

    enum ErrorType : uint8_t {
        PID_ERROR_NONE = 0U,
        MOTOR_BLOCKED,
    };

    struct Config {
        std::atomic<float> kp{0.0f};                     // 比例增益
        std::atomic<float> ki{0.0f};                     // 积分增益，积分时间单位为秒
        std::atomic<float> kd{0.0f};                     // 微分增益，微分时间单位为秒
        std::atomic<float> max_out{0.0f};                // 输出幅值上限，取绝对值后限幅
        std::atomic<float> integral_limit{0.0f};         // 积分累计输出的幅值上限，启用 integral_limit 选项时生效
        std::atomic<float> dead_band{0.0f};              // 误差死区阈值，与测量值同单位；需启用死区策略，非正值关闭
        std::atomic<float> coef_a{0.0f};                 // 变速积分衰减区间的误差绝对值上界，需大于 coef_b
        std::atomic<float> coef_b{0.0f};                 // 变速积分衰减区间的误差绝对值下界，需非负，与 coef_a 均为误差单位
        std::atomic<float> output_lpf_rc{0.0f};          // 输出低通滤波时间常数，单位秒；启用 output_filter 时生效
        std::atomic<float> derivative_lpf_rc{0.0f};      // 微分低通滤波时间常数，单位秒；启用 derivative_filter 时生效
        std::atomic<std::bitset<improvement_count>> improvement{};     // 附加功能
    };

    static_assert(std::atomic<float>::is_always_lock_free,
                  "当前工具链不能让原子变量无锁读写");
    static_assert(std::atomic<std::bitset<improvement_count>>::is_always_lock_free,
                  "当前工具链不能让原子变量无锁读写");


    PidController() : m_viewer{*this, ""} {}

    explicit PidController(const char *name) : m_viewer{*this, name} {}

    explicit PidController(const Config &config) : m_viewer{*this, ""} {
        configure(config);
    }
    PidController(const char *name, const Config &config)
        : m_viewer{*this, name} {
        configure(config);
    }

    PidController(const PidController &) = delete;
    PidController &operator=(const PidController &) = delete;
    PidController(PidController &&) = delete;
    PidController &operator=(PidController &&) = delete;

    /**
     * @brief 更新 PID 配置并重新初始化运行状态。
     * @param config 新的 PID 配置参数。
     * @note 包含内部状态重置，不得与 calculate() 并发调用。
     */
    void configure(const Config &config) {
        copy_config(config);
        init();
    }

    /**
     * @brief 初始化控制器运行状态。
     *
     * 清空输出项、误差状态、计时数据和故障状态，同时保留当前配置。
     */
    void init() {
        reset();
        m_error_count = 0U;
        m_error_type = PID_ERROR_NONE;
    }

    /**
     * @brief 计算一次 PID 控制输出。
     * @param measure 当前测量反馈值。
     * @param ref 目标参考值。
     * @param feedforward 本次绝对前馈补偿量，与控制输出同单位，默认不补偿。
     * @return 经过限幅后的控制器输出。
     * @note 构造、初始化或重置后的首次调用仅建立计时和采样基准，返回零输出。
     */
    ITCM_FUNCTION(pid_calculate)
    float calculate(float measure, float ref, float feedforward = 0.0f) {
        float error = ref - measure;

        const float dead_band = m_config.dead_band.load(kRelaxed);
        const bool is_in_deadband = dead_band > 0.0f && std::fabs(error) <= dead_band;

        const auto improvements = m_config.improvement.load(kRelaxed);
        if (is_in_deadband &&
            !improvements.test(deadband_hold_output) &&
            !improvements.test(deadband_zero_output) &&
            improvements.test(deadband_zero_error)) {
            error = 0.0f;
        }

        if (!m_dwt_cnt_ready) {
            // 丢弃首次时间差，等待下一次调用后再按真实采样间隔计算。
            (void)Dwt::instance().get_delta_t(&m_dwt_cnt);
            m_dwt_cnt_ready = true;
            m_measure.store(measure, kRelaxed);
            m_ref.store(ref, kRelaxed);
            m_err = error;
            m_last_measure = measure;
            m_earlier_measure = measure;
            m_last_err = m_err;
            m_earlier_err = m_err;
            return 0.0f;
        }

        if (has_improvement(error_handle)) {
            pid_error_handle();
        }

        m_dt = Dwt::instance().get_delta_t(&m_dwt_cnt);
        if (m_dt <= kMinDt) {
            m_dt = kMinDt;
        }

        m_measure.store(measure, kRelaxed);
        m_ref.store(ref, kRelaxed);
        m_err = error;

        if (!is_in_deadband || (!improvements.test(deadband_hold_output) &&
                               !improvements.test(deadband_zero_output))) {
            const float kp = m_config.kp.load(kRelaxed);
            const float ki = m_config.ki.load(kRelaxed);
            const float kd = m_config.kd.load(kRelaxed);
            if (has_improvement(increment_of_out)) {
                m_pout = kp * m_err - kp * m_last_err;
                m_iterm = ki * m_err * m_dt;
                m_dout = kd * (m_err + m_earlier_err - 2.0f * m_last_err) / m_dt;
            } else {
                m_pout = kp * m_err;
                m_iterm = ki * m_err * m_dt;
                m_dout = kd * (m_err - m_last_err) / m_dt;
            }

            m_ffout = feedforward;

            if (has_improvement(trapezoid_integral)) {
                apply_trapezoid_integral();
            }
            if (has_improvement(changing_integration_rate)) {
                apply_changing_integration_rate();
            }
            if (has_improvement(derivative_on_measurement)) {
                apply_derivative_on_measurement();
            }
            if (has_improvement(derivative_filter)) {
                apply_derivative_filter();
            }
            if (has_improvement(integral_limit)) {
                apply_integral_limit();
            }

            m_iout += m_iterm;

            if (has_improvement(increment_of_out)) {
                m_output = m_pout + m_iterm + m_dout + m_last_output_without_ff;
            } else {
                m_output = m_pout + m_iout + m_dout;
            }

            m_last_output_without_ff = m_output;
            m_output += m_ffout;

            if (has_improvement(output_filter)) {
                apply_output_filter();
            }
            output_limit();
            proportion_limit();
        } else if (improvements.test(deadband_hold_output)) {
            // 死区内保持上一帧的输出和积分累计值
            m_output = m_last_output;
            m_iterm = 0.0f;
            output_limit();
        } else {
            // 死区内停止输出并暂停积分，保留已有积分累计值。
            m_output = 0.0f;
            m_last_output_without_ff = 0.0f;
            m_iterm = 0.0f;
        }

        m_earlier_measure = m_last_measure;
        m_last_measure = measure;
        m_last_dout = m_dout;
        m_earlier_err = m_last_err;
        m_last_err = m_err;
        m_last_iterm = m_iterm;
        m_last_output = m_output;

        return m_output;
    }

    /**
     * @brief 重置控制器累计状态。
     *
     * 清空 PID 各项、历史采样值、输出历史和计时基准，同时保留当前配置和故障类型。
     * 下一次 calculate() 仅建立新的基准，返回零输出。
     */
    void reset() {
        m_ref.store(0.0f, kRelaxed);
        m_measure.store(0.0f, kRelaxed);
        m_iterm = 0.0f;
        m_err = 0.0f;
        m_pout = 0.0f;
        m_iout = 0.0f;
        m_dout = 0.0f;
        m_ffout = 0.0f;
        m_output = 0.0f;
        m_last_output_without_ff = 0.0f;
        m_last_output = 0.0f;
        m_last_measure = 0.0f;
        m_earlier_measure = 0.0f;
        m_last_err = 0.0f;
        m_earlier_err = 0.0f;
        m_last_iterm = 0.0f;
        m_last_dout = 0.0f;
        m_dwt_cnt = 0U;
        m_dwt_cnt_ready = false;
        m_dt = 0.0f;
    }

    /** @brief 获取 PID 配置的可修改引用。 */
    Config &config() { return m_config; }

    /** @brief 获取 PID 配置的只读引用。 */
    const Config &config() const { return m_config; }

    /** @brief 获取最近一次控制器输出。 */
    float output() const { return m_output; }

    /** @brief 获取最近一次参考值。 */
    float ref() const { return m_ref.load(kRelaxed); }

    /** @brief 获取最近一次测量值。 */
    float measure() const { return m_measure.load(kRelaxed); }

    /** @brief 获取最近一次控制误差。 */
    float err() const { return m_err; }

    /** @brief 获取最近一次比例输出项。 */
    float pout() const { return m_pout; }

    /** @brief 获取最近一次积分输出项。 */
    float iout() const { return m_iout; }

    /** @brief 获取最近一次微分输出项。 */
    float dout() const { return m_dout; }

    /** @brief 获取最近一次前馈输出项。 */
    float ffout() const { return m_ffout; }

    /** @brief 获取最近一次采样时间间隔。 */
    float dt() const { return m_dt; }

    /** @brief 获取当前连续错误计数。 */
    uint16_t error_count() const { return m_error_count; }

    /** @brief 获取当前 PID 错误类型。 */
    ErrorType error_type() const { return m_error_type; }

    /** @brief 获取控制器名称。 */
    const char *name() const { return m_viewer.name(); }

private:
    static constexpr float kMinDt = 1e-6f;
    static constexpr float kBlockedOutputRatio = 0.001f;
    static constexpr float kBlockedRefMin = 0.0001f;
    static constexpr float kBlockedErrorRatio = 0.95f;
    static constexpr uint16_t kBlockedCountLimit = 500U;

    void copy_config(const Config &config) {
        m_config.kp.store(config.kp.load(kRelaxed), kRelaxed);
        m_config.ki.store(config.ki.load(kRelaxed), kRelaxed);
        m_config.kd.store(config.kd.load(kRelaxed), kRelaxed);
        m_config.max_out.store(config.max_out.load(kRelaxed), kRelaxed);
        m_config.integral_limit.store(config.integral_limit.load(kRelaxed), kRelaxed);
        m_config.dead_band.store(config.dead_band.load(kRelaxed), kRelaxed);
        m_config.coef_a.store(config.coef_a.load(kRelaxed), kRelaxed);
        m_config.coef_b.store(config.coef_b.load(kRelaxed), kRelaxed);
        m_config.output_lpf_rc.store(config.output_lpf_rc.load(kRelaxed), kRelaxed);
        m_config.derivative_lpf_rc.store(config.derivative_lpf_rc.load(kRelaxed), kRelaxed);
        m_config.improvement.store(config.improvement.load(kRelaxed), kRelaxed);
    }

    /**
     * @brief 检查指定选项是否启用。
     * @param improvement 要查询的选项。
     * @return 若该选项已启用则返回 true。
     */
    bool has_improvement(Improvement improvement) const {
        return m_config.improvement.load(kRelaxed).test(improvement);
    }

    /**
     * @brief 对积分项应用梯形积分。
     */
    void apply_trapezoid_integral() {
        m_iterm = m_config.ki.load(kRelaxed) * (m_err + m_last_err) * 0.5f * m_dt;
    }

    /**
     * @brief 根据当前误差大小减小或关闭积分作用。
     *
     * 当误差较大且积分输出与误差同向时，抑制积分累积。
     */
    void apply_changing_integration_rate() {
        if (m_err * m_iout <= 0.0f) {
            return;
        }

        const float coef_a = m_config.coef_a.load(kRelaxed);
        const float coef_b = m_config.coef_b.load(kRelaxed);
        if (std::fabs(m_err) <= coef_b) {
            return;
        }
        if (std::fabs(m_err) <= coef_a + coef_b) {
            m_iterm *= (coef_a - std::fabs(m_err) + coef_b) / coef_a;
        } else {
            m_iterm = 0.0f;
        }
    }

    /**
     * @brief 限制积分贡献并防止积分继续饱和。
     */
    void apply_integral_limit() {
        const float temp_iout = m_iout + m_iterm;
        const float temp_output = has_improvement(increment_of_out)
                                      ? m_pout + m_iterm + m_dout + m_last_output_without_ff + m_ffout
                                      : m_pout + temp_iout + m_dout + m_ffout;

        const float max_out = std::abs(m_config.max_out.load(kRelaxed));
        if (std::abs(temp_output) > max_out && m_err * m_iout > 0.0f) {
            m_iterm = 0.0f;
        }

        const float integral_limit = std::abs(m_config.integral_limit.load(kRelaxed));
        if (std::abs(temp_iout) > integral_limit) {
            m_iterm = 0.0f;
            m_iout = std::clamp(temp_iout, -integral_limit, integral_limit);
        }
    }

    /**
     * @brief 根据测量值变化计算微分输出。
     *
     * 避免参考值突变引起的微分冲击。
     */
    void apply_derivative_on_measurement() {
        const float kd = m_config.kd.load(kRelaxed);
        const float measure = m_measure.load(kRelaxed);
        if (has_improvement(increment_of_out)) {
            m_dout = -kd * (measure + m_earlier_measure - 2.0f * m_last_measure) / m_dt;
        } else {
            m_dout = kd * (m_last_measure - measure) / m_dt;
        }
    }

    /**
     * @brief 对微分输出项应用低通滤波。
     */
    void apply_derivative_filter() {
        const float filter_rc = m_config.derivative_lpf_rc.load(kRelaxed);
        m_dout = m_dout * m_dt / (filter_rc + m_dt) +
                 m_last_dout * filter_rc / (filter_rc + m_dt);
    }

    /**
     * @brief 对最终输出应用低通滤波。
     */
    void apply_output_filter() {
        const float filter_rc = m_config.output_lpf_rc.load(kRelaxed);
        m_output = m_output * m_dt / (filter_rc + m_dt) +
                   m_last_output * filter_rc / (filter_rc + m_dt);
    }

    /**
     * @brief 将最终输出限制在配置的最大幅值范围内。
     */
    void output_limit() {
        const float max_out = std::abs(m_config.max_out.load(kRelaxed));
        m_output = std::clamp(m_output, -max_out, max_out);
    }

    /**
     * @brief 将比例项限制在配置的最大幅值范围内。
     */
    void proportion_limit() {
        const float max_out = std::abs(m_config.max_out.load(kRelaxed));
        m_pout = std::clamp(m_pout, -max_out, max_out);
    }

    /**
     * @brief 检测持续的堵转输出错误状态。
     *
     * 当控制器输出有效但测量值长期远离参考值时，递增错误计数。
     */
    void pid_error_handle() {
        const float ref = m_ref.load(kRelaxed);
        const float measure = m_measure.load(kRelaxed);
        if (std::fabs(m_output) < m_config.max_out.load(kRelaxed) * kBlockedOutputRatio ||
            std::fabs(ref) < kBlockedRefMin) {
            return;
        }

        if (std::fabs(ref - measure) / std::fabs(ref) > kBlockedErrorRatio) {
            ++m_error_count;
        } else {
            m_error_count = 0U;
        }

        if (m_error_count > kBlockedCountLimit) {
            m_error_type = MOTOR_BLOCKED;
        }
    }

    Config m_config{};
    std::atomic<float> m_ref{0.0f};
    std::atomic<float> m_measure{0.0f};
    float m_err = 0.0f;
    float m_pout = 0.0f;
    float m_iout = 0.0f;
    float m_dout = 0.0f;
    float m_ffout = 0.0f;
    float m_output = 0.0f;
    float m_iterm = 0.0f;
    float m_last_output_without_ff = 0.0f; // 未叠加前馈、未滤波及限幅的反馈输出历史。
    float m_last_output = 0.0f;     // 滤波、限幅后的最终输出历史。
    float m_last_measure = 0.0f;
    float m_earlier_measure = 0.0f;
    float m_last_err = 0.0f;
    float m_earlier_err = 0.0f;
    float m_last_iterm = 0.0f;
    float m_last_dout = 0.0f;
    float m_dt = 0.0f;
    uint32_t m_dwt_cnt = 0U;
    bool m_dwt_cnt_ready{false}; // 已记录有效的 DWT 计时基准。
    uint16_t m_error_count = 0U;
    ErrorType m_error_type = PID_ERROR_NONE;

    viewer::Object m_viewer;
};

template <>
struct viewer::Binding<PidController> {
    /** @brief 定义 PID 的五个参数槽位，空指针表示未使用的槽位。 */
    [[nodiscard]] static viewer::ParamDefs params(PidController& view) {
        auto& config = view.config();
        // 绑定参数
        // 参数名最好 ASCII，且不超过 5 个字符
        // .value 是参数对应的指针，如果要留空传空指针
        return {{
            {"kp", &config.kp},
            {"ki", &config.ki},
            {"kd", &config.kd},
            {"dband", &config.dead_band},
            {"max", &config.max_out},
        }};
    }

    /** @brief 在临界区内采集 PID 目标值和测量值。 */
    [[nodiscard]] static viewer::Sample sample(PidController& view) {
        taskENTER_CRITICAL();
        const viewer::Sample values{
            .ref = view.ref(),
            .measure = view.measure()
        };
        taskEXIT_CRITICAL();
        return values;
    }

    /** @brief 在临界区内同步重置 PID 的运行状态。 */
    static void reset(PidController& view) {
        taskENTER_CRITICAL();
        view.reset();
        taskEXIT_CRITICAL();
    }
};
