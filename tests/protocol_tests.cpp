#include "air_ctrl_protocol.hpp"
#include "test_support.hpp"
#include "travel_encoder.hpp"
#include "vesc_protocol.hpp"

#include <algorithm>
#include <fstream>
#include <limits>

namespace {

template <class Packet> void fixture(const char* file, const Packet& p) {
    std::ofstream f(file, std::ios::binary);
    f.write(reinterpret_cast<const char*>(&p), sizeof(p));
    CHECK(f.good());
}

void air_protocol() {
    using namespace air_ctrl;
    using namespace test;
    CHECK(kSim.air.mask() == 11);
    auto c = kSim;
    c.air.push_valve = c.air.claw_pump;
    CHECK(!valid_config(c));
    c.air = {1, {1, 2}, {2, 2}, {1, 1}, {2, 1}};
    CHECK(valid_config(c) && c.air.demand(true, false) == 3 && c.air.demand(true, true) == 15);
    c.air = {2, {5, 1}, {5, 2}, {}, {}};
    CHECK(valid_config(c) && c.air.mask() == 0x300);
    c.air.claw_valve.channel = 6;
    CHECK(!valid_config(c));
    const auto tx = SetOutputs::serialize({1, 11, 3});
    fixture("air.bin", tx);

    Decoder decoder(1);
    std::array<std::uint8_t, 22> meta{1, 1, 2, 1, 0, 0, 100};
    auto info = Info::serialize({1, meta});
    decoder.feed(info, 2);
    CHECK(!decoder.feedback().ready(2, 11));
    const auto status = Status::serialize({1, {1, 0, 3, 0}});
    auto bad = status;
    bad[22] ^= 0x12;
    decoder.feed(bad, 3);
    CHECK(!decoder.feedback().has_status);
    decoder.feed(Status::serialize({2, {2, 0, 3, 0}}), 3);
    CHECK(!decoder.feedback().has_status);
    decoder.feed(std::span(status).first(9), 4);
    CHECK(!decoder.feedback().has_status);
    decoder.feed(std::span(status).subspan(9), 5);
    CHECK(decoder.feedback().ready(5, 11) && decoder.feedback().actual == 3);
    CHECK(!decoder.feedback().ready(45, 11));
    std::array<std::uint8_t, 54> joined{};
    std::copy(info.begin(), info.end(), joined.begin());
    std::copy(status.begin(), status.end(), joined.begin() + 30);
    decoder.feed(joined, 90);
    CHECK(decoder.feedback().ready(90, 11));
    meta[6] = 0;
    decoder.feed(Info::serialize({1, meta}), 91);
    CHECK(!decoder.feedback().ready(91, 11));
    meta[6] = 100;
    meta[8] = 2;
    decoder.feed(Info::serialize({1, meta}), 92);
    CHECK(!decoder.feedback().ready(92, 11));
    meta[8] = 0;
    meta[4] = 2;
    decoder.feed(Info::serialize({1, meta}), 93);
    CHECK(!decoder.feedback().ready(93, 11));
}

void motors() {
    const auto v = vesc::encode(4, -500, 7);
    CHECK(v.id == 0x304 && v.data[0] == 0xFF && v.data[2] == 0xF2 && v.data[3] == 0x54);
    auto data = v.data;
    data[4] = 0xFF;
    data[5] = 0xF6;
    const auto fb = vesc::decode(data, 7);
    CHECK(fb && fb->rpm == -500 && fb->current_a == -1);
    CHECK(!vesc::decode(std::span(data).first(6), 7));
    CHECK(vesc::encode(5, 0, 7).id == 0x105);
    CHECK(vesc::encode(5, 0, 7, 50).id == 0x205);
    CHECK(vesc::encode(5, NAN, 7).id == 0x105);
    TravelEncoder encoder;
    CHECK(!encoder.online(0));
    data = {7, 3, 1, 0, 0x50, 0, 0, 0};
    CHECK(encoder.update(data, 100) && encoder.count == 20480 && encoder.travel_m == 0);
    CHECK(!encoder.update(std::span(data).first(6), 110));
    CHECK(!encoder.online(140));
}

void host() {
    using namespace host_comm;
    Inbox box;
    UpToDownPacket cmd{.flags = Run, .session = 5, .tx_seq = 0xFFFFFFFE};
    CHECK(!box.accept(cmd, 5));
    cmd.flags = 0;
    CHECK(box.accept(cmd, 5));
    cmd.flags = Run;
    cmd.tx_seq++;
    CHECK(box.accept(cmd, 7));
    cmd.tx_seq++;
    CHECK(box.accept(cmd, 10));
    CHECK(!box.accept(cmd, 100));
    CHECK(box.latest(159) && !box.latest(160));
    ++cmd.tx_seq;
    CHECK(!box.accept(cmd, 161));
    cmd.flags = 0;
    CHECK(box.accept(cmd, 162));
    cmd.flags = Run;
    ++cmd.tx_seq;
    cmd.cmd_vy = NAN;
    CHECK(!box.accept(cmd, 165));
    cmd.cmd_vy = 0;
    cmd.action = Action::Shoot;
    CHECK(!box.accept(cmd, 170));
    cmd.action_id = 6;
    cmd.head = 0xAA57;
    CHECK(!box.accept(cmd, 171));
    cmd.head = kUpToDownHead;
    CHECK(box.accept(cmd, 172));
    test::Rig rig;
    rig.shoot();
    fixture("command.bin", rig.packet());
    fixture("telemetry.bin", rig.t);
}

} // namespace

void protocol_tests() {
    air_protocol();
    motors();
    host();
}
