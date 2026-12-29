"""离线检查任务控制器。时间点用毫秒表示，避免测试依赖线程调度。"""
from dataclasses import replace
import json
import math
from pathlib import Path
import tempfile
import unittest

from mission import RUN, STOP, Mission, Observation, ShotTable, Stage, Velocity
from r3_link import Action, Command, Fault, Flags, Mode, Phase, Power, Ready, Result, Status, Telemetry
from rc_mission.control import Controller, Operator, parse_input, read_table


TABLE = ShotTable(2400, ((3, 600), (5, 900)))
KEYS = dict(start=False, arrived=False, ball=False, fire=False, cancel=False)


def buttons(ms, **pressed):
    return Operator(ms / 1000, **(KEYS | pressed))


class ControllerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fixture = Path(__file__).resolve().parents[1] / "build/tests/telemetry.bin"
        cls.idle = replace(Telemetry.unpack(fixture.read_bytes()), phase=Phase.IDLE,
                           result=Result.NONE, action_id=0, ready=0, target_rpm=0,
                           gyro=0, wheels=(0, 0, 0), online=0xFF)

    def tick(self, c, ms, **fields):
        now = ms / 1000
        stamp = dict(received=now, uptime_ms=1000 + ms, tx_seq=ms + 1, rx_seq=ms + 10)
        return c.step(now, replace(self.idle, **(stamp | fields)))

    def start(self, *, navigate=False):
        c = Controller(Mission(self.idle.session, TABLE, navigate=navigate))
        c.set_operator(buttons(0))
        self.assertEqual(self.tick(c, 0), RUN)
        c.set_operator(buttons(10, start=True))
        first = self.tick(c, 10)
        if navigate:
            self.assertEqual((c.mission.stage, first), (Stage.NAVIGATE, RUN))
        else:
            self.assertEqual((c.mission.stage, first.action, first.action_id),
                             (Stage.DRIBBLE, Action.DOUBLE_DRIBBLE, 1))
        return c

    def test_sync_and_held_start(self):
        c = Controller(Mission(self.idle.session, TABLE))
        self.assertEqual(c.step(0, None), STOP)
        self.assertEqual(self.tick(c, 10, session=0), STOP)
        c.set_operator(buttons(20, start=True))
        self.assertEqual(self.tick(c, 20, mode=Mode.SAFE), RUN)
        self.assertEqual(self.tick(c, 30), RUN)
        c.set_operator(buttons(40, start=True))
        self.assertEqual(self.tick(c, 40), RUN)
        c.set_operator(buttons(50))
        self.tick(c, 50)
        c.set_operator(buttons(60, start=True))
        self.assertEqual(self.tick(c, 60).action, Action.DOUBLE_DRIBBLE)

    def test_auto_loss_is_latched(self):
        for change in (dict(session=0), dict(mode=Mode.MANUAL, flags=Status.TAKEOVER),
                       dict(mode=Mode.SAFE), dict(mode=Mode.FAULT, fault=Fault.CAN_TX),
                       dict(power=Power.DRIVE), dict(flags=Status.FIXED_RIG),
                       dict(flags=Status.AIR_CHECKOUT)):
            with self.subTest(change=change):
                c = self.start()
                self.assertEqual(self.tick(c, 20, **change), STOP)
                self.assertEqual(self.tick(c, 30), STOP)
                self.assertEqual(c.mission.stage, Stage.STOPPED)

    def test_cancel_and_operator_timeout(self):
        c = self.start()
        c.set_operator(buttons(20, cancel=True))
        self.assertEqual(self.tick(c, 20), STOP)
        for resumed in (False, True):
            c = self.start()
            self.assertEqual(self.tick(c, 90).action, Action.DOUBLE_DRIBBLE)
            if resumed:
                c.set_operator(buttons(120))
            self.assertEqual(self.tick(c, 120), STOP)

    def test_delayed_buttons_do_not_replay_start(self):
        c = Controller(Mission(self.idle.session, TABLE))
        c.set_operator(buttons(0))
        self.tick(c, 0)
        c.set_operator(buttons(20))
        c.set_operator(buttons(10, start=True))
        self.assertEqual(self.tick(c, 20), RUN)
        self.tick(c, 80)
        c.set_operator(buttons(130, start=True))
        self.assertEqual(self.tick(c, 130), RUN)
        self.assertEqual(c.mission.stage, Stage.WAIT)

    def test_frozen_control_or_downlink(self):
        # 一直收到递增的网络包序号，也可能是控制任务已停或下行不通。
        for frozen in (dict(uptime_ms=1010), dict(rx_seq=20)):
            with self.subTest(frozen=frozen):
                c = self.start()
                c.set_operator(buttons(70))
                self.assertEqual(self.tick(c, 70, **frozen).action, Action.DOUBLE_DRIBBLE)
                self.assertEqual(self.tick(c, 120, **frozen), STOP)

    def test_late_ack_cannot_hide_a_gap(self):
        c = self.start()
        c.set_operator(buttons(70))
        self.assertEqual(self.tick(c, 70, rx_seq=20).action, Action.DOUBLE_DRIBBLE)
        self.assertEqual(self.tick(c, 120, rx_seq=21), STOP)  # 上次确认在第 10 ms。

    def test_clock_regression_and_stall(self):
        for change in (dict(uptime_ms=1001), dict(rx_seq=11), dict(received=0.005)):
            c = self.start()
            self.assertEqual(self.tick(c, 20, **change), STOP)
        for ms in (5, 120):
            c = self.start()
            c.set_operator(buttons(80))
            self.assertEqual(self.tick(c, ms), STOP)
        c = self.start()
        self.assertEqual(c.step(0.09, None).action, Action.DOUBLE_DRIBBLE)
        c.set_operator(buttons(100))
        self.assertEqual(self.tick(c, 120), STOP)  # 恢复收包不能掩盖中断。

    def test_uint32_wrap(self):
        c = Controller(Mission(self.idle.session, TABLE))
        c.set_operator(buttons(0))
        self.tick(c, 0, uptime_ms=0xFFFFFFFA, rx_seq=0xFFFFFFFF)
        c.set_operator(buttons(10, start=True))
        self.assertEqual(self.tick(c, 10, uptime_ms=4, rx_seq=0).action, Action.DOUBLE_DRIBBLE)

    def test_arrival_requires_new_press_and_stopped_chassis(self):
        c = self.start(navigate=True)
        c.set_velocity(Velocity(0.005, 1, 0, 0))
        c.set_operator(buttons(20, arrived=True))
        self.assertEqual(self.tick(c, 20), RUN)
        c.set_velocity(Velocity(0.03, 0.2, -0.1, 0.4))
        c.set_velocity(Velocity(0.02, 0, 0, 0))
        self.assertEqual(self.tick(c, 30), Command(Flags.RUN, vx=0.2, vy=-0.1, wz=0.4))
        c.set_velocity(Velocity(0.04, 0, 0, 0))
        self.assertEqual(self.tick(c, 40), RUN)
        c.set_operator(buttons(50))
        self.tick(c, 50)
        c.set_operator(buttons(60, arrived=True))
        cmd = self.tick(c, 60)
        self.assertEqual((cmd.action, cmd.action_id), (Action.DOUBLE_DRIBBLE, 1))
        c.set_velocity(Velocity(0.07, 1, 1, 0))
        self.assertEqual(self.tick(c, 70), cmd)

    def test_unsafe_arrival(self):
        for change in (dict(gyro=-0.05), dict(wheels=(0, -3, 0)), dict(phase=Phase.RETRACT),
                       *(dict(online=0xFF ^ bit) for bit in (1, 2, 4, 128))):
            with self.subTest(change=change):
                c = self.start(navigate=True)
                c.set_operator(buttons(20, arrived=True))
                c.set_velocity(Velocity(0.02, 0, 0, 0))
                self.assertEqual(self.tick(c, 20, **change), STOP)
        c = self.start(navigate=True)
        c.set_operator(buttons(20, arrived=True))
        c.set_velocity(Velocity(0.02, 0, 0.1, 0))
        self.assertEqual(self.tick(c, 20), STOP)

    def test_navigation_timeout(self):
        # 第一帧迟到、行驶中断流，都不允许一帧新速度把任务救活。
        for moving in (False, True):
            for resumed in (False, True):
                with self.subTest(moving=moving, resumed=resumed):
                    c = self.start(navigate=True)
                    if moving:
                        c.set_velocity(Velocity(0.02, 0.1, 0, 0))
                    c.set_operator(buttons(80))
                    self.assertEqual(self.tick(c, 80).vx, 0.1 if moving else 0)
                    if resumed:
                        c.set_velocity(Velocity(0.13, 0.1, 0, 0))
                    self.assertEqual(self.tick(c, 130), STOP)
                    self.assertEqual(c.mission.stage, Stage.STOPPED)

    def test_navigation_bounds(self):
        for values in ((math.nan, 0, 0, 0), (0, 5.1, 0, 0), (0, 0, -6, 0), (0, 0, 0, math.inf)):
            with self.assertRaises(ValueError):
                Velocity(*values)
        c = self.start(navigate=True)
        c.set_velocity(Velocity(0.03, 1, 0, 0))
        self.assertEqual(self.tick(c, 20), STOP)

    def test_continuous_navigation(self):
        c = self.start(navigate=True)
        for ms in range(20, 510, 10):
            if ms % 40 == 20:
                c.set_velocity(Velocity(ms / 1000, 0.2, 0, 0))
                c.set_operator(buttons(ms))
            self.assertEqual(self.tick(c, ms), Command(Flags.RUN, vx=0.2))

    def test_observation_and_fire_edges(self):
        c = self.start()
        load = self.tick(c, 20, action_id=1, result=Result.DONE, bounces=2)
        self.assertEqual(load.action, Action.LOAD)
        c.set_operator(buttons(30, ball=True, fire=True))
        self.assertEqual(self.tick(c, 30, action_id=2, result=Result.DONE), RUN)
        obs = Observation(0xFFFFFFFF, 0.03, 4, 0)
        c.set_target(obs)
        c.set_target(replace(obs, captured=0.04, range_m=5))
        c.set_target(replace(obs, frame=1, captured=0.02))
        self.assertEqual(c.target, obs)
        self.assertEqual(self.tick(c, 40, ready=Ready.ALL).action, Action.NONE)
        c.set_operator(buttons(50, ball=True))
        self.tick(c, 50)
        c.set_target(replace(obs, frame=1, captured=0.06))
        c.set_operator(buttons(60, ball=True, fire=True))
        cmd = self.tick(c, 60, ready=Ready.ALL)
        self.assertEqual((cmd.action, cmd.action_id, cmd.observation_id, cmd.launch_rpm),
                         (Action.SHOOT, 3, 1, 750))


class InputTest(unittest.TestCase):
    def parse(self, topic, **fields):
        packet = dict(session=42, stamp_ns=980_000_000) | fields
        return parse_input(topic, json.dumps(packet), 42, 1_000_000_000, 2.0)

    def test_operator(self):
        self.assertEqual(self.parse("operator", **(KEYS | dict(start=True))), buttons(1980, start=True))
        for bad in (dict(session=43), dict(session=42.0), dict(stamp_ns=0),
                    dict(stamp_ns=1_000_000_001), dict(stamp_ns=900_000_000),
                    dict(fire=1), dict(ball="true"), dict(extra=False)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.parse("operator", **(KEYS | bad))
        with self.assertRaises(ValueError):
            self.parse("operator", start=True)

    def test_target(self):
        fields = dict(frame=1, range_m=4.5, yaw_error_rad=-0.2)
        self.assertEqual(self.parse("target", **fields), Observation(1, 1.98, 4.5, -0.2))
        for bad in (dict(stamp_ns=924_999_999), dict(frame=True), dict(frame=0),
                    dict(frame=2**32), dict(range_m=0), dict(range_m=10**400),
                    dict(range_m=math.inf), dict(yaw_error_rad=math.nan),
                    dict(yaw_error_rad=3.2), dict(launch_rpm=600)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.parse("target", **(fields | bad))

    def test_read_table(self):
        data = dict(hoop_mm=2400, points=[[3, 600], [5, 900]])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "shots.json"
            path.write_text(json.dumps(data), encoding="utf-8-sig")
            self.assertEqual(read_table(path), TABLE)
            for bad in (dict(hoop_mm=True), dict(hoop_mm=65536), dict(notes="试投"),
                        dict(points=[]), dict(points=[[3, 600], [3, 900]]),
                        dict(points=[[3, True], [4, 600]]), dict(points=[[3, 600], [4, 2801]])):
                path.write_text(json.dumps(data | bad), encoding="utf-8")
                with self.subTest(bad=bad), self.assertRaises(ValueError):
                    read_table(path)
