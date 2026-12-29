"""ROS 2 只送入带时间戳的输入，由单个定时器统一收发 R3 UDP。"""
from __future__ import annotations

import json
import math
import time

from mission import STOP, Stage, Velocity
from r3_link import Link
from .control import Controller, PERIOD_S, parse_input
from .odometry import Odometry
from .web_server import State


def read_velocity(msg, wall_ns: int, now: float) -> Velocity:
    stamp = msg.header.stamp
    captured_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if (msg.header.frame_id != "base_link" or not 0 <= stamp.nanosec < 1_000_000_000 or
            not 0 < captured_ns <= wall_ns):
        raise ValueError("导航速度要用 base_link 和采样时的系统时间")
    v, w = msg.twist.linear, msg.twist.angular
    if v.z or w.x or w.y:
        raise ValueError("全向底盘只接收 vx、vy、wz")
    return Velocity(now - (wall_ns - captured_ns) / 1e9, v.x, v.y, w.z)


class Bridge:
    def __init__(self, node, link: Link, state: State, control: Controller | None,
                 odom: Odometry | None):
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry as OdomMsg
        from std_msgs.msg import String

        self.node = node
        self.link = link
        self.state = state
        self.control = control
        self.odom = odom
        self._string = String
        self._odom_msg = OdomMsg
        self._status = node.create_publisher(String, "/rc/telemetry_json", 1)
        if odom:
            self._pose = node.create_publisher(OdomMsg, "/rc/odom_high_rate", 1)
        self._stops_left = 3
        if control:
            node.create_subscription(String, "/r3/operator_json", self.on_operator, 1)
            node.create_subscription(String, "/r3/target_json", self.on_target, 1)
            node.create_subscription(TwistStamped, "/r3/cmd_vel", self.on_velocity, 1)
        node.create_timer(PERIOD_S, self.tick)

    def close(self):
        if self.control and self._stops_left:
            self.link.send(STOP)

    def on_operator(self, msg):
        try:
            op = parse_input("operator", msg.data, self.link.session, time.time_ns(), time.monotonic())
            self.control.set_operator(op)
        except (ValueError, OverflowError, RecursionError):
            # 旧会话、乱序或格式错误不能刷新操作员心跳。
            return

    def on_target(self, msg):
        try:
            obs = parse_input("target", msg.data, self.link.session, time.time_ns(), time.monotonic())
            self.control.set_target(obs)
        except (ValueError, OverflowError, RecursionError):
            return

    def on_velocity(self, msg):
        try:
            velocity = read_velocity(msg, time.time_ns(), time.monotonic())
        except ValueError:
            if self.control.mission.stage == Stage.NAVIGATE:
                self.control.mission.stop("导航速度或坐标系无效")
            return
        self.control.set_velocity(velocity)

    def tick(self):
        t = self.link.receive(0.0)
        now = time.monotonic()
        if self.control:
            cmd = self.control.step(now, t)
            plan = self.control.mission
            if plan.stage not in (Stage.DONE, Stage.STOPPED):
                self.link.send(cmd)
            elif self._stops_left:
                self.link.send(STOP)
                self._stops_left -= 1
            else:
                cmd = None
            self.state.update(t, plan.stage.name, plan.reason, cmd)
        else:
            self.state.update(t)

        # 先完成本周期 UDP 提交，再做面向显示的序列化。
        data = json.dumps(self.state.snapshot(now), ensure_ascii=False, allow_nan=False)
        self._status.publish(self._string(data=data))
        if self.odom and t:
            pose = self.odom.update(t)
            if pose:
                msg = self._odom_msg()
                msg.header.stamp = self.node.get_clock().now().to_msg()
                msg.header.frame_id = "odom"
                msg.child_frame_id = "base_link"
                p, v = msg.pose.pose, msg.twist.twist
                p.position.x, p.position.y = pose.x, pose.y
                p.orientation.z, p.orientation.w = math.sin(pose.yaw / 2), math.cos(pose.yaw / 2)
                v.linear.x, v.linear.y, v.angular.z = pose.vx, pose.vy, pose.wz
                self._pose.publish(msg)


def spin(link: Link, state: State, control: Controller | None, odom: Odometry | None, args):
    import rclpy

    rclpy.init(args=args)
    node = rclpy.create_node("r3_mission")
    try:
        if control and node.get_parameter("use_sim_time").value:
            raise ValueError("实车模式需要系统时钟，请关闭 use_sim_time")
        bridge = Bridge(node, link, state, control, odom)
        try:
            rclpy.spin(node)
        finally:
            bridge.close()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
