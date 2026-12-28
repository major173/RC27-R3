#pragma once

#include "air_ctrl_feedback.hpp"
#include "frame_parser.hpp"

#include <array>
#include <cstdint>
#include <span>

namespace air_ctrl {

using Region = frame::RegionTag<0>;
using Check = frame::Crc<Region, frame::CrcType::Crc16Modbus>;
using Byte = frame::Field<std::uint8_t>;
using Word = frame::Field<std::uint16_t>;

template <std::uint8_t Command>
using Query = frame::Frame<frame::Header<0xAA, 0x55>, frame::Begin<Region>, frame::Header<0x10>,
                           Byte, frame::Header<Command, 0>, frame::End<Region>, Check>;

using SetOutputs =
    frame::Frame<frame::Header<0xAA, 0x55>, frame::Begin<Region>, frame::Header<0x10>, Byte,
                 frame::Header<0x10, 4>, Word, Word, frame::End<Region>, Check>;

template <std::uint8_t Command, std::uint8_t Size>
using Reply = frame::Frame<frame::Header<0xAA, 0x55>, frame::Begin<Region>, frame::Header<0x12>,
                           Byte, frame::Header<Command, Size>,
                           frame::Field<std::array<std::uint8_t, Size>>, frame::End<Region>, Check>;

using PingRequest = Query<0x01>;
using GetInfo = Query<0x02>;
using Status = Reply<0x10, 16>;
using Ping = Reply<0x01, 16>;
using Info = Reply<0x02, 22>;
static_assert(SetOutputs::size() == 12 && Status::size() == 24 && Info::size() == 30);

/// @brief 复用 TR2 的流解析器，支持 DMA 分片、粘包、CRC 错误后的重新同步。
class Decoder {
public:
    explicit Decoder(std::uint8_t id) : m_id{id} {}
    Decoder(const Decoder&) = delete;
    Decoder& operator=(const Decoder&) = delete;

    void feed(std::span<const std::uint8_t> data, std::uint32_t now) {
        m_now = now;
        (void)m_parser.feed_and_parse(data);
    }

    [[nodiscard]] const Feedback& feedback() const { return m_feedback; }

private:
    using Parser = frame::FrameParser<Status, Ping, Info>;
    static std::uint16_t word(const std::uint8_t* bytes) {
        return static_cast<std::uint16_t>(bytes[0] | (bytes[1] << 8));
    }

    static void status(Parser& parser, const Status::DataTuple& frame) {
        auto& self = *static_cast<Decoder*>(parser.m_callback_context);
        const auto& [id, data] = frame;
        if (id != self.m_id || data[0] != id) return;
        auto& fb = self.m_feedback;
        fb.state = data[1];
        fb.actual = word(&data[2]);
        fb.pulse = word(&data[4]);
        fb.faults = word(&data[6]);
        fb.status_ms = self.m_now;
        fb.has_status = true;
    }

    static void info(Parser& parser, const Info::DataTuple& frame) {
        auto& self = *static_cast<Decoder*>(parser.m_callback_context);
        const auto& [id, data] = frame;
        if (id != self.m_id || data[0] != 1 || data[3] != id) return;
        auto& fb = self.m_feedback;
        fb.interlock = data[4];
        fb.timeout_ms = word(&data[6]);
        fb.failsafe = word(&data[8]);
        fb.info_ms = self.m_now;
        fb.has_info = true;
    }

    std::uint8_t m_id;
    std::uint32_t m_now{};
    Feedback m_feedback;
    Parser m_parser{{status, status, info}, this};
};

} // namespace air_ctrl
