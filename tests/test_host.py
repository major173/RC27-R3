from dataclasses import replace
import math
import os
from pathlib import Path
import socket
import subprocess
import time
import unittest

from bench import BenchShot
from mission import Mission, Observation, ShotTable, Stage
from r3_link import (
    DOWN, UP, Action, Command, Fault, Flags, Link, Mode, Phase, Power, Ready, Result, Status,
    Telemetry,
)

BUILD = Path(__file__).resolve().parents[1] / "build/tests"
TABLE = ShotTable(2400, ((3.0, 600.0), (5.0, 900.0)))


class WireTest(unittest.TestCase):
    def test_downlink_matches_cpp(self):
        cmd = Command(Flags(7), Action.SHOOT, 1, 4, 0, 2400, range_m=4, launch_rpm=800)
        self.assertEqual(DOWN.size, 52)
        self.assertEqual(cmd.pack(42, 102), (BUILD / "command.bin").read_bytes())
        for invalid in (replace(cmd, launch_rpm=math.nan), replace(cmd, action_id=0),
                        replace(cmd, flags=Flags(0)), replace(cmd, observation_id=0)):
            with self.assertRaises(ValueError):
                invalid.pack(42, 102)

    def test_telemetry_from_cpp(self):
        data = (BUILD / "telemetry.bin").read_bytes()
        t = Telemetry.unpack(data)
        self.assertEqual(UP.size, 100)
        self.assertEqual((t.session, t.action_id, t.ready, t.mode, t.phase),
                         (42, 1, 255, Mode.AUTO, Phase.OUTWARD))
        self.assertAlmostEqual(t.travel_m, 0.01)
        self.assertEqual(t.target_rpm, 800)
        for invalid in (data[:-1], data + b"!", b"XX" + data[2:]):
            with self.assertRaises(ValueError):
                Telemetry.unpack(invalid)

    def test_field_order_and_masks(self):
        # 每个位置给不同数值，防止同类型同长度字段被调换后仍能通过尺寸检查。
        data = UP.pack(
            0x53AC, 1, 15, 10, 11, 12, 13, 14, 0x188, 0xDF,
            2, 10, 1, 11, 0x7A, 0x3A, 2, 0,
            21, 22, 23, 24, 25, 26, *range(1, 13),
        )
        t = Telemetry.unpack(data)
        self.assertEqual(t.power, Power.ALL)
        self.assertEqual(t.flags, Status.PERMIT | Status.FIXED_RIG | Status.AIR_CHECKOUT)
        self.assertEqual(t.ready, Ready.ALL & ~Ready.BALL)
        self.assertEqual((t.session, t.tx_seq, t.rx_seq, t.uptime_ms, t.action_id),
                         (10, 11, 12, 13, 14))
        self.assertEqual((t.mode, t.phase, t.result, t.fault),
                         (Mode.AUTO, Phase.BRAKE, Result.RUNNING, Fault.DESYNC))
        self.assertEqual((t.online, t.limits, t.bounces, t.air_state), (0x7A, 0x3A, 2, 0))
        self.assertEqual((t.air_requested, t.air_actual, t.air_faults, t.air_timeout_ms),
                         (21, 22, 23, 24))
        self.assertEqual((t.gate_out_count, t.gate_home_count), (25, 26))
        self.assertEqual(t.wheels, (1, 2, 3))
        self.assertEqual(t.launch, (4, 5))
        self.assertEqual((t.target_rpm, t.travel_m, t.reach_rad, t.yaw, t.gyro), (6, 7, 8, 9, 10))
        self.assertEqual(t.gate_rpm, (11, 12))

        for index, value in [(1, 0), (10, 255), (11, 255), (24, math.inf), (-1, math.nan)]:
            with self.subTest(index=index), self.assertRaises(ValueError):
                fields = list(UP.unpack(data))
                fields[index] = value
                Telemetry.unpack(UP.pack(*fields))

    def test_airctrl_modbus_crc(self):
        data = (BUILD / "air.bin").read_bytes()
        self.assertEqual(data[:10].hex(), "aa55100110040b000300")
        crc = 0xFFFF
        for byte in data[2:-2]:
            crc ^= byte
            for _ in range(8):
                crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
        self.assertEqual(crc.to_bytes(2, "little"), data[10:])

    def test_udp_loopback(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as board:
            board.bind(("127.0.0.1", 0))
            board.settimeout(1)
            link = Link(("127.0.0.1", 0), board.getsockname())
            try:
                link.send(Command())
                data, peer = board.recvfrom(2048)
                self.assertEqual(data, Command().pack(link.session, 1))
                report = (BUILD / "telemetry.bin").read_bytes()
                board.sendto(report[:-1], peer)
                board.sendto(report, peer)
                self.assertEqual(link.receive(0.5).ready, 255)
                board.sendto(report, peer)
                self.assertIsNone(link.receive(0.03))
                for seq in (1, 2, 4, 4, 3):
                    frame = bytearray(report)
                    frame[8:12] = seq.to_bytes(4, "little")
                    board.sendto(frame, peer)
                self.assertEqual(link.receive(0.5).tx_seq, 4)
                self.assertIsNone(link.receive(0.01))
            finally:
                link.close()


class MissionTest(unittest.TestCase):
    def setUp(self):
        base = Telemetry.unpack((BUILD / "telemetry.bin").read_bytes())
        self.idle = replace(base, received=0, phase=Phase.IDLE, result=Result.NONE, action_id=0)
        self.mission = Mission(self.idle.session, TABLE)

    def test_ack_matches_action(self):
        m = self.mission
        first = m.step(0, self.idle, start=True)
        self.assertEqual(first.action, Action.DOUBLE_DRIBBLE)
        old = replace(self.idle, action_id=99, bounces=2, result=Result.DONE)
        self.assertEqual(m.step(0.01, old), first)
        load = m.step(0.02, replace(old, action_id=first.action_id))
        self.assertEqual((load.action, load.action_id), (Action.LOAD, 2))
        self.assertEqual(m.step(0.03, replace(old, action_id=1)), load)
        aborted = replace(old, action_id=2, result=Result.ABORTED, fault=Fault.LIMITS)
        self.assertEqual(m.step(0.04, aborted), Command())
        self.assertEqual((m.stage, m.reason), (Stage.STOPPED, "LIMITS"))

    def test_shot_retry_ages_original_observation(self):
        m = self.mission
        m.stage = Stage.AIM
        shot = m.step(0, self.idle, Observation(5, -0.02, 4, 0), ball=True, fire=True)
        self.assertEqual((shot.action, shot.action_id, shot.age_ms), (Action.SHOOT, 3, 20))
        retry = m.step(0.03, self.idle, Observation(6, 0.03, 5, 0), ball=True)
        self.assertEqual(retry, replace(shot, age_ms=50))
        self.assertEqual(m.step(0.061, self.idle, ball=True), Command())
        self.assertEqual(m.stage, Stage.STOPPED)

    def test_accepted_shot_sends_only_heartbeat(self):
        m = self.mission
        m.stage = Stage.AIM
        shot = m.step(0, self.idle, Observation(3, 0, 4, 0), ball=True, fire=True)
        active = replace(self.idle, action_id=shot.action_id, result=Result.RUNNING)
        self.assertEqual(m.step(0.09, active), Command(Flags.RUN))
        self.assertEqual(m.step(0.095, replace(active, result=Result.DONE)), Command())
        self.assertEqual(m.stage, Stage.DONE)

    def test_telemetry_and_operator_interlocks(self):
        m = self.mission
        self.assertEqual(m.step(0, None), Command())
        self.assertEqual(m.step(0, replace(self.idle, session=123)), Command())
        self.assertEqual(m.step(0, self.idle), Command(Flags.RUN))
        self.assertEqual(m.step(0.1, self.idle, start=True), Command())
        self.assertEqual(m.stage, Stage.STOPPED)
        self.assertEqual(m.step(0.11, replace(self.idle, received=0.11), start=True), Command())

    def test_alignment_and_wheel_authority(self):
        m = self.mission
        m.stage = Stage.AIM
        obs = Observation(7, 0, 4, -0.7)
        cmd = m.step(0, self.idle, obs, ball=True, fire=True)
        self.assertEqual((cmd.wz, cmd.launch_rpm, cmd.action), (-0.4, 750, Action.NONE))
        manual = replace(self.idle, mode=Mode.MANUAL)
        self.assertEqual(m.step(0.01, manual, obs, ball=True), Command())
        self.assertEqual(m.stage, Stage.STOPPED)

    def test_calibration(self):
        for distance, expected in [(3, 600), (5, 900), (4, 750), (9, None), (math.nan, None)]:
            self.assertEqual(TABLE.lookup(distance), expected)
        with self.assertRaises(ValueError):
            ShotTable(2400, ((5, 800), (3, 600)))
        with self.assertRaises(ValueError):
            ShotTable(3050, ((4, 888),))

    def test_no_fire_on_old_frame_or_held_button(self):
        now = time.monotonic()
        t = replace(self.idle, received=now)
        m = Mission(42, TABLE)
        m.stage = Stage.AIM
        old = Observation(1, now - 1, 4, 0)
        self.assertEqual(m.step(now, t, old, ball=True, fire=True).action, Action.NONE)
        fresh = Observation(2, now, 4, 0)
        self.assertEqual(m.step(now, t, fresh, ball=True, fire=True).action, Action.NONE)
        m.step(now, t, fresh, ball=True)
        self.assertEqual(m.step(now, t, fresh, ball=True, fire=True).action, Action.SHOOT)
        self.assertEqual(m.step(now + 1, t, fresh), Command())
        self.assertEqual(m.stage, Stage.STOPPED)

    def test_fixed_rig(self):
        now = time.monotonic()
        t = replace(self.idle, received=now)
        vehicle = BenchShot(42, 4, 2400, 500)
        self.assertEqual(vehicle.step(t, now, True), Command())
        self.assertTrue(vehicle.finished)
        t = replace(t, power=Power.LAUNCH, flags=t.flags | Status.FIXED_RIG, ready=0xDF)
        bench = BenchShot(42, 4, 2400, 500)
        self.assertEqual(bench.step(replace(t, session=8), now, True), Command())
        self.assertEqual(bench.step(replace(t, ready=0xDE), now, True).action, Action.NONE)
        self.assertEqual(bench.step(t, now).action, Action.NONE)
        self.assertEqual(bench.step(t, now, True).action, Action.SHOOT)
        self.assertEqual(bench.step(t, now, True).action_id, 1)
        self.assertEqual(bench.step(replace(t, action_id=1, result=Result.DONE), now), Command())
        self.assertTrue(bench.finished)
        self.assertEqual(bench.step(t, now, True), Command())

    def test_end_to_end(self):
        # Python 主机每 10 ms 发一帧。对端是同一套 C++ 收包、仲裁和机构状态机。
        m = Mission(123, TABLE)
        t = None
        phases = set()
        trace = []
        last_state = None
        with subprocess.Popen([os.environ["R3_TEST_BINARY"], "--simulate"],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE) as sim:
            for i in range(800):
                now = i * 0.01
                obs = Observation(i // 3 + 1, (i // 3) * 0.03, 4, 0)
                ready = t is not None and t.ready == Ready.ALL and m.stage == Stage.AIM
                command = m.step(now, t, obs, start=i == 6, ball=True, fire=ready)
                sim.stdin.write(command.pack(m.session, i + 1))
                sim.stdin.flush()
                t = replace(Telemetry.unpack(sim.stdout.read(UP.size)), received=now)
                phases.add(t.phase)
                state = (m.stage, t.phase, t.result, t.fault, t.bounces, t.action_id)
                if state != last_state:
                    trace.append(f"{i * 10:4} ms  {m.stage.name:9} {t.phase.name:12} {t.result.name:9} "
                                 f"#{t.action_id} bounces={t.bounces} air={t.air_requested:03x} "
                                 f"gates=({t.gate_out_count},{t.gate_home_count}) {t.fault.name}")
                last_state = state
                if m.stage in (Stage.DONE, Stage.STOPPED):
                    break
            sim.stdin.close()
            self.assertEqual(sim.wait(timeout=3), 0)
        (BUILD / "mission_trace.txt").write_text("\n".join(trace) + "\n", encoding="utf-8")
        self.assertEqual(m.stage, Stage.DONE, m.reason + "\n" + "\n".join(trace))
        self.assertTrue({Phase.PUSH, Phase.CATCH, Phase.RELEASE, Phase.BRAKE} <= phases)
        self.assertEqual((t.bounces, t.gate_out_count, t.gate_home_count), (2, 1, 1))
        self.assertEqual((t.air_requested, t.target_rpm), (0, 0))
