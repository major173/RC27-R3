#include "actuators.hpp"
#include "test_support.hpp"

#include <algorithm>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

namespace {
using namespace r3;

/// @brief 复用固件的通信、仲裁和三路 CAN 交接。仅传感器和总线提交结果由 PC 合成。
class Simulator {
public:
    bool exchange(const UpToDownPacket& pkt, DownToUpPacket& reply) {
        if (!m_inbox.accept(pkt, m_rig.in.now)) return false;
        ++m_seq;
        for (unsigned i = 0; i < 10; ++i)
            tick(); // 主机 100 Hz，板端 1 kHz
        reply = m_rig.ctrl.telemetry(m_rig.in, m_rig.out);
        reply.tx_seq = m_seq;
        return true;
    }

private:
    void tick() {
        auto& in = m_rig.in;
        ++in.now;
        in.rc.permit = m_seq > 3;
        in.host = m_inbox.latest(in.now);
        sample(in);

        m_rig.out = m_rig.ctrl.periodic(in);
        m_tx.publish(in, m_rig.out);
        m_reach_rad_s = send(Bus::Reach).reach_rad_s;
        m_launch_rpm = send(Bus::Launch).launch_rpm;
        const auto drive = send(Bus::Chassis);
        CHECK(drive.wheels == m_rig.out.wheels);
        CHECK(m_tx.tx_ok() && m_tx.air(in.now) == m_rig.out.air);
    }

    Outputs send(Bus bus) {
        const auto now = m_rig.in.now;
        const auto cmd = m_tx.read(bus, now);
        m_tx.finish(bus, cmd.seq, now, true);
        return cmd.out;
    }

    void sample(Inputs& in) const {
        auto& fb = in.sensors;
        // 理想轮速跟随，用上一周期的输出验证反馈顺序和停车判据。
        fb.wheels = m_rig.out.wheels;
        fb.tx_failed = !m_tx.tx_ok();
        fb.launch_ms.fill(in.now);
        fb.air.status_ms = fb.air.info_ms = in.now;
        fb.air.actual = m_tx.air(in.now);

        auto& limits = fb.limits;
        if (m_reach_rad_s != 0) {
            limits.inner = m_reach_rad_s > 0;
            limits.outer = !limits.inner;
        }
        // 虚拟传动每转走 0.16 m，只让测试覆盖去程、过门、制动和回程，不预测实车球速。
        constexpr auto& cfg = test::kSim.launch;
        constexpr float kTravelPerRev = 0.16f;
        fb.launch.fill(m_launch_rpm);
        const float step = m_launch_rpm * kTravelPerRev / 60'000;
        fb.travel_m = std::clamp(fb.travel_m + step, cfg.home_m, cfg.end_m);
        const bool out = fb.travel_m >= cfg.end_m;
        const bool home = fb.travel_m <= cfg.home_m;
        if (out && !limits.gate_out) ++limits.out_count;
        if (home && !limits.gate_home) ++limits.home_count;
        limits.gate_out = out;
        limits.gate_home = home;
    }

    test::Rig m_rig;
    host_comm::Inbox m_inbox;
    Actuators m_tx{test::kSim};
    std::uint32_t m_seq{};
    float m_reach_rad_s{};
    float m_launch_rpm{};
};
} // namespace

int simulate() {
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    Simulator sim;
    host_comm::UpToDownPacket pkt;
    host_comm::DownToUpPacket reply;
    while (std::fread(&pkt, sizeof(pkt), 1, stdin) == 1) {
        if (!sim.exchange(pkt, reply)) return 2;
        if (std::fwrite(&reply, sizeof(reply), 1, stdout) != 1) return 3;
        std::fflush(stdout);
    }
    return 0;
}
