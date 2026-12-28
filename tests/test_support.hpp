#pragma once

#include "auto_coordinator.hpp"
#include "sim_config.hpp"

#include <cstdio>
#include <cstdlib>

inline unsigned checks = 0;
#define CHECK(test)                                                                                \
    do {                                                                                           \
        ++checks;                                                                                  \
        if (!(test)) {                                                                             \
            std::fprintf(stderr, "%s:%d check failed: %s\n", __FILE__, __LINE__, #test);           \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

namespace test {

using namespace r3;

struct Rig {
    Config config{kSim};
    OmniChassis chassis{config.drive};
    BallHandler handler;
    Launcher launcher;
    auto_mission::AutoCoordinator ctrl{config, chassis, handler, launcher};
    Inputs in{};
    Outputs out{};
    DownToUpPacket t{};
    bool respond{true};
    bool update_vision{true};
    bool update_motors{true};

    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;

    Rig() {
        in.now = 1000;
        in.rc = {.online = true, .automatic = true};
        auto& s = in.sensors;
        s.online = 0xFF;
        s.air.has_info = s.air.has_status = true;
        s.air.state = 0;
        s.air.timeout_ms = 100;
        s.limits = {.reach_wired = true, .gates_wired = true, .outer = true, .gate_home = true};
        s.travel_m = config.launch.home_m;
        in.host = host_comm::Received{};
        auto& p = packet();
        p.session = 42;
        p.flags = host_comm::Run | host_comm::TargetValid | host_comm::BallConfirmed;
        p.hoop_mm = 2400;
        p.observation_id = 1;
        p.range_m = 4;
        p.launch_rpm = 800;
    }

    UpToDownPacket& packet() { return in.host->packet; }
    void tick(unsigned n = 1) {
        for (unsigned i = 0; i < n; ++i) {
            ++in.now;
            if (update_motors) in.sensors.launch_ms.fill(in.now);
            auto& fb = in.sensors.air;
            if (respond) {
                fb.status_ms = fb.info_ms = in.now;
                fb.actual = out.air;
            }
            if (in.host) {
                in.host->received_ms = in.now;
                ++packet().tx_seq;
                if (update_vision && in.now % 30 == 0) ++packet().observation_id;
            }
            out = ctrl.periodic(in);
            t = ctrl.telemetry(in, out);
        }
    }
    void arm() {
        in.rc.permit = false;
        tick();
        in.rc.permit = true;
        tick(100);
    }
    void request(Action action, unsigned id = 1) {
        packet().action_id = id;
        packet().action = action;
        tick();
    }
    void shoot() {
        arm();
        CHECK(t.ready == kAllReady);
        request(Action::Shoot);
        CHECK(phase() == Phase::Outward);
        CHECK(out.launch_rpm == 800);
    }
    void arrive() {
        auto& s = in.sensors;
        s.limits.gate_home = false;
        ++s.limits.home_count;
        s.travel_m = config.launch.end_m;
        s.limits.gate_out = true;
        ++s.limits.out_count;
        s.launch = {721, 735};
        tick();
        CHECK(phase() == Phase::ReverseWait && out.launch_rpm == 0);
        CHECK(t.gate_rpm[0] == 721 && t.gate_rpm[1] == 735);
        s.launch = {};
        tick(config.launch.reverse_wait_ms + 1);
        CHECK(phase() == Phase::Return && out.launch_rpm == -120);
    }
    Phase phase() const { return static_cast<Phase>(t.phase); }
    Result result() const { return static_cast<Result>(t.result); }
    Fault fault() const { return static_cast<Fault>(t.fault); }
    Mode mode() const { return static_cast<Mode>(t.mode); }
    void check_off() const {
        CHECK(out.launch_rpm == 0 && out.brake_ma == 0 && out.air == 0 && out.reach_rad_s == 0);
        for (auto rpm : out.wheels)
            CHECK(rpm == 0);
    }
};

} // namespace test
