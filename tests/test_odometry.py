from dataclasses import replace
import math
import unittest

from r3_link import Fault, Mode, Phase, Result, Telemetry
from rc_mission.odometry import Odometry


RADIUS = 0.08
ARM = 0.3


def wheel_rpm(vx, vy, wz):
    """按固件前、左、右的安装角生成轮端 rpm。"""
    return tuple(
        (-math.sin(a) * vx + math.cos(a) * vy + ARM * wz) * 30 / (math.pi * RADIUS)
        for a in (0, math.tau / 3, -math.tau / 3)
    )


FORWARD = Telemetry(
    power=0, session=1, tx_seq=1, rx_seq=0, uptime_ms=100, action_id=0, flags=0, ready=0,
    mode=Mode.SAFE, phase=Phase.IDLE, result=Result.NONE, fault=Fault.NONE, online=0x87,
    limits=0, bounces=0, air_state=0, air_requested=0, air_actual=0, air_faults=0,
    air_timeout_ms=0, gate_out_count=0, gate_home_count=0, wheels=wheel_rpm(1, 0, 0),
    launch=(0, 0), target_rpm=0, travel_m=0, reach_rad=0, yaw=0, gyro=0,
    gate_rpm=(0, 0), received=0,
)


class OdometryTest(unittest.TestCase):
    def test_geometry(self):
        for invalid in (0, -1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                Odometry(invalid, ARM)
            with self.assertRaises(ValueError):
                Odometry(RADIUS, invalid)

    def test_inverse_kinematics(self):
        for vx, vy, wz in [(1, 0, 0), (0, 1, 0), (0, 0, 1), (-0.3, 0.4, -0.7)]:
            t = replace(FORWARD, wheels=wheel_rpm(vx, vy, wz), yaw=1.2)
            pose = Odometry(RADIUS, ARM).update(t)
            self.assertEqual((pose.x, pose.y, pose.yaw), (0, 0, 0))
            self.assertAlmostEqual(pose.vx, vx)
            self.assertAlmostEqual(pose.vy, vy)
            self.assertAlmostEqual(pose.wz, wz)

    def test_clock_and_yaw_wrap(self):
        odom = Odometry(RADIUS, ARM)
        odom.update(replace(FORWARD, uptime_ms=0xFFFFFFF0, yaw=math.pi - 0.01))
        pose = odom.update(replace(FORWARD, uptime_ms=4, yaw=-math.pi + 0.01))
        self.assertAlmostEqual(pose.yaw, 0.02)
        self.assertAlmostEqual(pose.x, 0.02 * math.cos(0.01))
        self.assertAlmostEqual(pose.y, 0.02 * math.sin(0.01))

    def test_repeated_snapshot_and_braking(self):
        odom = Odometry(RADIUS, ARM)
        odom.update(FORWARD)
        self.assertIsNone(odom.update(replace(FORWARD, tx_seq=2)))
        pose = odom.update(replace(FORWARD, uptime_ms=120, wheels=(0, 0, 0)))
        self.assertAlmostEqual(pose.x, 0.01)

    def test_pose_relative_to_start_and_body_velocity(self):
        odom = Odometry(RADIUS, ARM)
        still = replace(FORWARD, wheels=(0, 0, 0), yaw=-math.pi / 2)
        odom.update(still)
        for i in range(1, 101):
            odom.update(replace(still, uptime_ms=100 + i * 20, yaw=still.yaw * (1 - i / 100)))
        pose = odom.update(replace(FORWARD, uptime_ms=2120))
        self.assertAlmostEqual(pose.x, 0)
        self.assertAlmostEqual(pose.y, 0.01)
        self.assertAlmostEqual(pose.yaw, math.pi / 2)
        self.assertAlmostEqual(pose.vx, 1)
        self.assertAlmostEqual(pose.vy, 0)

    def test_missing_sensor_and_clock_reset(self):
        t = replace(FORWARD, uptime_ms=115)
        offline = [replace(t, online=0xFF ^ bit) for bit in (1, 2, 4, 128)]
        invalid = [replace(t, uptime_ms=5), replace(t, yaw=math.nan),
                   replace(t, wheels=(0, math.inf, 0)), replace(t, wheels=(0, 0))]
        for bad in offline + invalid:
            odom = Odometry(RADIUS, ARM)
            odom.update(FORWARD)
            odom.update(replace(FORWARD, uptime_ms=110))
            self.assertIsNone(odom.update(bad))
            pose = odom.update(replace(FORWARD, uptime_ms=120, yaw=1))
            self.assertAlmostEqual(pose.x, 0.01)
            self.assertEqual(pose.yaw, 0)
            self.assertAlmostEqual(odom.update(replace(FORWARD, uptime_ms=130, yaw=1)).x, 0.02)

    def test_no_motion_inferred_during_gap(self):
        for t in (replace(FORWARD, uptime_ms=200), replace(FORWARD, uptime_ms=110, received=0.2)):
            odom = Odometry(RADIUS, ARM)
            odom.update(FORWARD)
            pose = odom.update(replace(t, yaw=1.2))
            self.assertEqual((pose.x, pose.y, pose.yaw), (0, 0, 0))
            resumed = odom.update(replace(t, uptime_ms=t.uptime_ms + 20, yaw=1.2))
            self.assertAlmostEqual(resumed.x, 0.02)
