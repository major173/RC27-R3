#pragma once

#include "asserter.hpp"
#include "frame_parser.hpp"
#include "rtos_utility.hpp"
#include "static_list.hpp"
#include "static_string.hpp"
#include "uart_port_dma.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <tuple>

namespace viewer {

/** @brief 参数名称与业务对象的原子浮点参数绑定，value 为空时表示未使用的槽位。 */
struct Param {
    std::string_view name{};
    std::atomic<float>* value{nullptr};
};

/** @brief 固定五个协议槽位的参数定义，未初始化的项默认为空槽位。 */
using ParamDefs = std::array<Param, 5>;

/** @brief 一次采集的目标值和测量值。 */
struct Sample {
    float ref{};
    float measure{};
};

template <typename T>
struct Binding;

namespace detail {

inline constexpr std::size_t kParameterCount = std::tuple_size_v<ParamDefs>;
inline constexpr uint8_t kUnusedId = 0xFF;

using CheckedRegion = frame::RegionTag<0>;
using Byte = frame::Field<uint8_t>;
using Float = frame::Field<float>;
using Name = std::array<char, 32>;
using ParamName = std::array<char, 5>;
using ParamNames = std::array<ParamName, kParameterCount>;
using Parameters = std::array<float, kParameterCount>;
using Channels = std::array<uint8_t, 4>;
using ExtendedChannels = std::array<uint8_t, 8>;

// Type 的线上编码也属于 CRC 校验区域。
template <uint8_t Type, typename... Payload>
using Packet = frame::Frame<
    frame::Header<0xA5>, frame::Begin<CheckedRegion>,
    frame::Header<static_cast<uint8_t>(Type ^ 0x5A)>, Payload...,
    frame::End<CheckedRegion>, frame::Crc<CheckedRegion>>;

using ReadObject = Packet<0x11, Byte>;
using SelectChannels = Packet<0x12, Byte, Byte, Byte, Byte>;
using SetObject = Packet<0x13, Byte, Float, Float, Float, Float, Float>;
using ReadMetadata = Packet<0x14, Byte>;
using ResetObject = Packet<0x15, Byte>;
using SelectExtendedChannels = Packet<0x16, Byte, Byte, Byte, Byte, Byte, Byte, Byte, Byte>;
using ObjectInfo = Packet<0x91, Byte, Byte, Float, Float, Float, Float, Float>;
using Monitor = Packet<0x92, frame::Field<uint32_t>,
    Byte, Float, Float, Byte, Float, Float,
    Byte, Float, Float, Byte, Float, Float>;
using ExtendedMonitor = Packet<0x96, frame::Field<uint32_t>,
    Byte, Float, Float, Byte, Float, Float,
    Byte, Float, Float, Byte, Float, Float,
    Byte, Float, Float, Byte, Float, Float,
    Byte, Float, Float, Byte, Float, Float>;
using Ack = Packet<0x93, Byte, Byte, Byte, Float, Float, Float, Float, Float>;
using ObjectMetadata = Packet<0x94, Byte, Byte, frame::Field<Name>,
    frame::Field<ParamName>, frame::Field<ParamName>, frame::Field<ParamName>,
    frame::Field<ParamName>, frame::Field<ParamName>>;

static_assert(ReadObject::size() == 5 && SelectChannels::size() == 8);
static_assert(SetObject::size() == 25 && ReadMetadata::size() == 5 && ResetObject::size() == 5);
static_assert(ObjectInfo::size() == 26 && Monitor::size() == 44);
static_assert(Ack::size() == 27 && ObjectMetadata::size() == 63);
static_assert(SelectExtendedChannels::size() == 12 && ExtendedMonitor::size() == 80);

struct TxFrame {
    std::array<uint8_t, ObjectMetadata::size()> bytes{};
    std::size_t length{};
};

} // namespace detail

class Service;

/** @brief 由调用方持有的观测对象，构造时通过 Binding<T> 自动登记。 */
class Object {
    friend class Service;

public:
    /**
     * @brief 登记一个具备五参数、采样和同步重置绑定的对象。
     * @param name 原始观测对象名称，构造时静默截断至 31 字节。
     * @note 参数名在此处静默截断至 5 字节，不验证字符编码。
     * @note 调用 registered() 检查登记结果；可在 RTOS 启动前构造。
     *       params() 在登记时仅调用一次，后续读写使用缓存的参数指针。
     *       空槽位不影响登记，读取返回 0，写入时跳过。
     *       可选 Binding<T>::on_set() 在整组参数写完后同步调用。
     *       可选 Binding<T>::readback() 提供业务对象当前状态的参数回读。
     */
    template <typename T>
    explicit Object(T& object, std::string_view name);

    /** @brief 接入 C 字符串名称，空指针按空名称处理。 */
    template <typename T>
    explicit Object(T& object, const char* name)
        : Object(object, std::string_view{name == nullptr ? "" : name}) {}

    /** @brief 获取构造时保存的观测对象名称。 */
    [[nodiscard]] const char* name() const { return m_name.c_str(); }

    Object(const Object&) = delete;
    Object& operator=(const Object&) = delete;
    Object(Object&&) = delete;
    Object& operator=(Object&&) = delete;

    /** @brief 返回观测对象是否已成功登记。 */
    [[nodiscard]] bool registered() const { return m_id != detail::kUnusedId; }

    /** @brief 获取协议编号，登记失败时为 0xFF。 */
    [[nodiscard]] uint8_t id() const { return m_id; }

private:
    using Parameters = detail::Parameters;
    void* m_object;
    StaticString<detail::Name{}.size() - 1> m_name{};
    std::array<std::atomic<float>*, detail::kParameterCount> m_parameters{};
    detail::ParamNames m_param_names{};
    Sample (*m_sample)(void*);
    void (*m_reset)(void*);
    void (*m_on_set)(void*){nullptr};
    Parameters (*m_readback)(const void*){nullptr};
    bool (*m_validate)(const void*, const Parameters&){nullptr};
    uint8_t m_id{detail::kUnusedId};
    StaticListNode<Object> m_node{*this};
};

/**
 * @brief 五参数观测服务，支持四通道和八通道采样，所有运行接口由同一任务串行调用。
 * @note 观测对象在开始通信前登记，且业务对象和观测对象须持续存活、地址固定。
 */
class Service {
    friend class Object;
    static constexpr std::size_t kChannelCount = 8;
    static constexpr std::size_t kObjectCapacity = 255;
    static constexpr std::size_t kResponseCapacity = 10;
    static constexpr std::size_t kReceiveBufferSize = 64;
    static constexpr std::size_t kReceiveBudget = 128;
    static constexpr std::size_t kMinRequestSize = detail::ReadObject::size();
    static constexpr uint32_t kReceiveTimeoutMs = 20;
    static constexpr uint32_t kMonitorPeriodMs = 10;
    static constexpr uint32_t kExtendedMonitorPeriodMs = 20;

    using Parameters = detail::Parameters;
    using Channels = detail::ExtendedChannels;
    using Parser = frame::FrameParser<
        detail::ReadObject, detail::SelectChannels,
        detail::SetObject, detail::ReadMetadata, detail::ResetObject, detail::SelectExtendedChannels>;

    enum class Status : uint8_t {
        Ok = 0,
        ObjectNotFound = 1,
        InvalidParameter = 2,
        InvalidChannel = 3,
    };

public:
    /** @brief 观测对象名称字段的字节数，包含结尾 NUL，与帧格式保持一致。 */
    static constexpr std::size_t kNameSize = detail::Name{}.size();

    using Port = UartPortDma<128, 128, 512>;

    Service() = delete;

    /**
     * @brief 绑定已初始化且启用接收流缓冲区的串口。
     * @note 清空解析缓存、响应队列和通道配置；periodic() 启动或恢复停止的接收。
     *       串口须持续存活。其他发送者在同一任务中提交完整帧。
     */
    static void bind(Port& port) {
        m_uart_port = &port;
        m_parser.reset();
        m_response_head = 0;
        m_response_count = 0;
        m_channels.fill(detail::kUnusedId);
        m_extended_monitor = false;
        m_last_received_ms = rtos::now_ms();
        m_last_monitor_ms = m_last_received_ms - kMonitorPeriodMs;
    }

    /**
     * @brief 在任务中推进接收、请求处理、响应发送和四通道监视，建议每毫秒调用。
     * @note 每轮最多消费 128 字节，串口忙或响应队列满时下一轮继续。
     *       类型绑定的 sample()、reset()、validate() 在本任务中同步执行。
     */
    static void periodic() {
        if (m_uart_port == nullptr) return;
        flush_response();
        receive_requests();
        flush_response();
        update_monitor(rtos::now_ms());
    }

private:
    static void register_object(Object& object) {
        Object* existing = nullptr;
        m_objects.for_each([&](Object& candidate) {
            if (candidate.m_object == object.m_object && candidate.m_sample == object.m_sample)
                existing = &candidate;
        });
        if (existing != nullptr) {
            object.m_id = existing->m_id;
            return;
        }
        if (m_object_count == kObjectCapacity) return;
        if (!m_objects.push_front(&object.m_node)) return;
        object.m_id = static_cast<uint8_t>(m_object_count++);
    }

    static Object* get_object(uint8_t id) {
        if (id == detail::kUnusedId) return nullptr;
        Object* result = nullptr;
        m_objects.for_each([&](Object& object) {
            if (object.m_id == id) result = &object;
        });
        return result;
    }

    static Parameters read_parameters(const Object& object) {
        if (object.m_readback != nullptr) return object.m_readback(object.m_object);
        Parameters values{};
        for (std::size_t i = 0; i < detail::kParameterCount; ++i) {
            const auto* parameter = object.m_parameters[i];
            if (parameter != nullptr)
                values[i] = parameter->load(std::memory_order_relaxed);
        }
        return values;
    }

    static bool validate_parameters(const Object& object, const Parameters& values) {
        if (!std::ranges::all_of(values, [](float value) { return std::isfinite(value); }))
            return false;
        return object.m_validate == nullptr || object.m_validate(object.m_object, values);
    }

    static void handle_read_object(uint8_t id) {
        const auto* object = get_object(id);
        const auto status = object == nullptr ? Status::ObjectNotFound : Status::Ok;
        const auto values = object == nullptr ? Parameters{} : read_parameters(*object);
        enqueue_response<detail::ObjectInfo>(std::tuple{
            static_cast<uint8_t>(status), id,
            values[0], values[1], values[2], values[3], values[4]});
    }

    static void handle_read_metadata(uint8_t id) {
        const auto* object = get_object(id);
        const auto status = object == nullptr ? Status::ObjectNotFound : Status::Ok;
        detail::Name name{};
        detail::ParamNames parameter_names{};
        if (object != nullptr) {
            std::copy_n(object->m_name.data(), object->m_name.size(), name.begin());
            parameter_names = object->m_param_names;
        }
        enqueue_response<detail::ObjectMetadata>(std::tuple{
            static_cast<uint8_t>(status), id, name, parameter_names[0], parameter_names[1],
            parameter_names[2], parameter_names[3], parameter_names[4]});
    }

    static void handle_set_object(uint8_t id, const Parameters& values) {
        auto* object = get_object(id);
        if (object == nullptr) {
            enqueue_ack(0x13, Status::ObjectNotFound, id);
            return;
        }
        if (!validate_parameters(*object, values)) {
            enqueue_ack(0x13, Status::InvalidParameter, id, read_parameters(*object));
            return;
        }
        for (std::size_t i = 0; i < detail::kParameterCount; ++i) {
            auto* parameter = object->m_parameters[i];
            if (parameter != nullptr)
                parameter->store(values[i], std::memory_order_relaxed);
        }
        // 可选绑定在五个参数写完后一次提交业务指令，避免拆成多次动作。
        if (object->m_on_set != nullptr) object->m_on_set(object->m_object);
        enqueue_ack(0x13, Status::Ok, id, read_parameters(*object));
    }

    template <std::size_t Count>
    static void handle_select_channels(const std::array<uint8_t, Count>& channels) {
        constexpr uint8_t command = Count == kChannelCount ? 0x16 : 0x12;
        for (std::size_t i = 0; i < Count; ++i) {
            if (channels[i] == detail::kUnusedId) continue;
            if (get_object(channels[i]) == nullptr) {
                enqueue_ack(command, Status::ObjectNotFound, detail::kUnusedId);
                return;
            }
            for (std::size_t j = 0; j < i; ++j) {
                if (channels[i] == channels[j]) {
                    enqueue_ack(command, Status::InvalidChannel, detail::kUnusedId);
                    return;
                }
            }
        }
        m_channels.fill(detail::kUnusedId);
        std::copy(channels.begin(), channels.end(), m_channels.begin());
        m_extended_monitor = Count == kChannelCount;
        m_last_monitor_ms = rtos::now_ms() - kExtendedMonitorPeriodMs;
        enqueue_ack(command, Status::Ok, detail::kUnusedId);
    }

    static void handle_reset_object(uint8_t id) {
        auto* object = get_object(id);
        if (object == nullptr) {
            enqueue_ack(0x15, Status::ObjectNotFound, id);
            return;
        }
        object->m_reset(object->m_object);
        enqueue_ack(0x15, Status::Ok, id, read_parameters(*object));
    }

    template <typename Frame>
    static void enqueue_response(const typename Frame::DataTuple& values) {
        static_assert(Frame::size() <= detail::ObjectMetadata::size(),
                      "观测服务响应必须能放入待发帧缓冲区");
        // receive_requests() 在喂入数据前为可能解析出的全部响应预留位置。
        RUNTIME_ASSERT(m_response_count < kResponseCapacity);
        const auto bytes = Frame::serialize(values);
        const auto tail = (m_response_head + m_response_count) % kResponseCapacity;
        auto& pending = m_responses[tail];
        std::copy(bytes.begin(), bytes.end(), pending.bytes.begin());
        pending.length = bytes.size();
        ++m_response_count;
    }

    static void enqueue_ack(uint8_t command, Status status, uint8_t id,
                            const Parameters& values = {}) {
        enqueue_response<detail::Ack>(std::tuple{
            command, static_cast<uint8_t>(status), id,
            values[0], values[1], values[2], values[3], values[4]});
    }

    static void flush_response() {
        if (m_response_count == 0 || m_uart_port->is_transmitting()) return;
        const auto& pending = m_responses[m_response_head];
        if (m_uart_port->start_transmit_dma(
                std::span<const uint8_t>{pending.bytes.data(), pending.length}) != HAL_OK) return;
        m_response_head = (m_response_head + 1) % kResponseCapacity;
        --m_response_count;
    }

    static void receive_requests() {
        if (!m_uart_port->is_receiving()) return;

        std::array<uint8_t, kReceiveBufferSize> buffer{};
        std::size_t budget = kReceiveBudget;
        while (budget != 0) {
            const auto response_bytes = (kResponseCapacity - m_response_count) * kMinRequestSize;
            const auto buffered = m_parser.buffered_size();
            if (response_bytes <= buffered) return;
            const auto count = std::min({buffer.size(), budget, response_bytes - buffered});
            const auto received = m_uart_port->m_rx_stream_buffer.receive_to(
                std::span{buffer}.first(count), 0);
            if (received == 0) {
                // 队列背压期间可能已有后续字节到达，先排空输入再判断半帧超时。
                if (buffered != 0 &&
                    static_cast<uint32_t>(rtos::now_ms() - m_last_received_ms) >= kReceiveTimeoutMs)
                    m_parser.reset();
                return;
            }
            m_last_received_ms = rtos::now_ms();
            m_parser.feed_and_parse(std::span{buffer}.first(received));
            budget -= received;
        }
    }

    static void update_monitor(uint32_t now_ms) {
        const auto period_ms = m_extended_monitor ? kExtendedMonitorPeriodMs : kMonitorPeriodMs;
        if (m_response_count != 0 || m_uart_port->is_transmitting() ||
            static_cast<uint32_t>(now_ms - m_last_monitor_ms) < period_ms) return;
        if (std::ranges::all_of(m_channels, [](uint8_t id) { return id == detail::kUnusedId; })) return;

        std::array<std::tuple<uint8_t, float, float>, kChannelCount> channels{};
        for (std::size_t i = 0; i < kChannelCount; ++i) {
            Sample sample{};
            const auto* object = get_object(m_channels[i]);
            if (object != nullptr) sample = object->m_sample(object->m_object);
            channels[i] = {m_channels[i], sample.ref, sample.measure};
        }
        const auto values = std::tuple_cat(
            std::tuple{now_ms}, channels[0], channels[1], channels[2], channels[3]);
        if (m_extended_monitor) {
            const auto bytes = detail::ExtendedMonitor::serialize(std::tuple_cat(
                values, channels[4], channels[5], channels[6], channels[7]));
            if (m_uart_port->start_transmit_dma(bytes) == HAL_OK) m_last_monitor_ms = now_ms;
        } else {
            const auto bytes = detail::Monitor::serialize(values);
            if (m_uart_port->start_transmit_dma(bytes) == HAL_OK) m_last_monitor_ms = now_ms;
        }
    }

    inline static Port* m_uart_port{nullptr};
    inline static StaticList<Object> m_objects{};
    inline static std::size_t m_object_count{};
    inline static std::array<detail::TxFrame, kResponseCapacity> m_responses{};
    inline static std::size_t m_response_head{};
    inline static std::size_t m_response_count{};
    inline static Channels m_channels{
        detail::kUnusedId, detail::kUnusedId, detail::kUnusedId, detail::kUnusedId,
        detail::kUnusedId, detail::kUnusedId, detail::kUnusedId, detail::kUnusedId};
    inline static bool m_extended_monitor{};
    inline static uint32_t m_last_received_ms{};
    inline static uint32_t m_last_monitor_ms{};
    inline static Parser m_parser{Parser::Callbacks{
        [](Parser&, const detail::ReadObject::DataTuple& values) {
            handle_read_object(std::get<0>(values));
        },
        [](Parser&, const detail::SelectChannels::DataTuple& values) {
            const auto [channel_0, channel_1, channel_2, channel_3] = values;
            handle_select_channels(detail::Channels{channel_0, channel_1, channel_2, channel_3});
        },
        [](Parser&, const detail::SetObject::DataTuple& values) {
            const auto [id, param_0, param_1, param_2, param_3, param_4] = values;
            handle_set_object(id, {param_0, param_1, param_2, param_3, param_4});
        },
        [](Parser&, const detail::ReadMetadata::DataTuple& values) {
            handle_read_metadata(std::get<0>(values));
        },
        [](Parser&, const detail::ResetObject::DataTuple& values) {
            handle_reset_object(std::get<0>(values));
        },
        [](Parser&, const detail::SelectExtendedChannels::DataTuple& values) {
            std::apply([](auto... ids) { handle_select_channels(detail::ExtendedChannels{ids...}); }, values);
        },
    }};
};

template <typename T>
Object::Object(T& object, std::string_view name)
    : m_object(&object),
      m_sample([](void* value) { return Binding<T>::sample(*static_cast<T*>(value)); }),
      m_reset([](void* value) { Binding<T>::reset(*static_cast<T*>(value)); }) {
    static_assert(std::same_as<decltype(Binding<T>::params(object)), ParamDefs>,
                  "观测服务参数绑定必须返回 viewer::ParamDefs");
    static_assert(std::same_as<decltype(Binding<T>::reset(object)), void>,
                  "观测服务重置绑定必须同步完成并返回 void");
    m_name = StaticString<Service::kNameSize - 1>{name};

    const auto parameters = Binding<T>::params(object);
    for (std::size_t i = 0; i < detail::kParameterCount; ++i) {
        const auto& parameter = parameters[i];
        const auto length = std::min(parameter.name.size(), m_param_names[i].size());
        std::copy_n(parameter.name.begin(), length, m_param_names[i].begin());
        m_parameters[i] = parameter.value;
    }

    if constexpr (requires(const T& value, const Parameters& values) {
        { Binding<T>::validate(value, values) } -> std::convertible_to<bool>;
    }) {
        m_validate = [](const void* value, const Parameters& values) {
            return static_cast<bool>(Binding<T>::validate(*static_cast<const T*>(value), values));
        };
    }
    if constexpr (requires(T& value) { { Binding<T>::on_set(value) } -> std::same_as<void>; }) {
        m_on_set = [](void* value) { Binding<T>::on_set(*static_cast<T*>(value)); };
    }
    if constexpr (requires(const T& value) { { Binding<T>::readback(value) } -> std::same_as<Parameters>; }) {
        m_readback = [](const void* value) { return Binding<T>::readback(*static_cast<const T*>(value)); };
    }
    Service::register_object(*this);
}

} // namespace viewer
