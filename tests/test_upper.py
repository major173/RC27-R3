"""用实际的任务、ROS 回调和 C++ 主控代码生成回放。消息容器和时钟由 PC 提供。"""
from contextlib import redirect_stderr
from dataclasses import replace
import io
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from mission import STOP, Mission, ShotTable, Stage
from r3_link import UP, Telemetry
from rc_mission.control import Controller
from rc_mission.odometry import Odometry
from rc_mission.ros_bridge import Bridge, read_velocity
from rc_mission.web_server import State, serve
from rc_mission.workbench import REPLAY, load_model, page
from upper import arguments, run

BUILD = Path(__file__).resolve().parents[1] / "build/tests"
CLOCK = 1_800_000_000_000_000_000


def odom_msg():
    return Obj(header=Obj(), pose=Obj(pose=Obj(position=Obj(), orientation=Obj())),
               twist=Obj(twist=Obj(linear=Obj(), angular=Obj())))


def velocity_msg(stamp_ns, vx=0.0, vy=0.0, wz=0.0):
    sec, nsec = divmod(stamp_ns, 10**9)
    return Obj(header=Obj(frame_id="base_link", stamp=Obj(sec=sec, nanosec=nsec)),
               twist=Obj(linear=Obj(x=vx, y=vy, z=0.0), angular=Obj(x=0.0, y=0.0, z=wz)))


def make_bridge(link, control=None, odom=None):
    messages = {"geometry_msgs.msg": Obj(TwistStamped=Obj), "std_msgs.msg": Obj(String=Obj),
                "nav_msgs.msg": Obj(Odometry=odom_msg)}
    node = Mock()
    pubs = {}
    node.create_publisher.side_effect = lambda cls, name, depth: pubs.setdefault(name, Mock())
    with patch.dict(sys.modules, messages):
        bridge = Bridge(node, link, State("ros"), control, odom)
    return bridge, pubs


class SimLink:
    session = 123

    def __init__(self, sim):
        self.sim = sim
        self.seq = 0
        self.last = None

    def receive(self, timeout):
        return self.last

    def send(self, cmd):
        self.seq += 1
        self.sim.stdin.write(cmd.pack(self.session, self.seq))
        self.sim.stdin.flush()
        self.last = replace(Telemetry.unpack(self.sim.stdout.read(UP.size)), received=self.now)


class UpperTest(unittest.TestCase):
    def test_bridge_replay(self):
        # 这些合成点只和 C++ 测试配置配套，不能导入实车。
        table = ShotTable(2400, ((3.0, 600.0), (5.0, 900.0)))
        plan = Mission(SimLink.session, table, navigate=True)
        frames = []
        with subprocess.Popen([os.environ["R3_TEST_BINARY"], "--simulate"],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE) as sim:
            link = SimLink(sim)
            bridge, pubs = make_bridge(link, Controller(plan), Odometry(0.1, 0.3))
            with patch("rc_mission.ros_bridge.time") as clock:
                aim_at = None
                for i in range(800):
                    link.now = i / 100
                    ns = CLOCK + 10_000_000 * i
                    clock.monotonic.return_value = link.now
                    clock.time_ns.return_value = ns
                    if plan.stage == Stage.NAVIGATE:
                        bridge.on_velocity(velocity_msg(ns, vx=0.25 if i < 90 else 0.0))
                    if plan.stage == Stage.AIM:
                        if aim_at is None:
                            aim_at = i
                        if i % 3 == 0:
                            target = dict(session=link.session, stamp_ns=ns, frame=i,
                                          range_m=4.0, yaw_error_rad=0.08 if i < aim_at + 30 else 0.0)
                            bridge.on_target(Obj(data=json.dumps(target)))
                    op = dict(session=link.session, stamp_ns=ns, start=i == 6, arrived=i == 100,
                              ball=True, fire=aim_at is not None and i == aim_at + 75, cancel=False)
                    bridge.on_operator(Obj(data=json.dumps(op)))
                    bridge.tick()
                    snapshot = json.loads(pubs["/rc/telemetry_json"].publish.call_args.args[0].data)
                    if snapshot["telemetry"]:
                        frames.append(dict(ms=(i - 1) * 10, **snapshot))
                    if plan.stage in (Stage.DONE, Stage.STOPPED):
                        break
            sim.stdin.close()
            self.assertEqual(sim.wait(timeout=3), 0)
        self.assertEqual(plan.stage, Stage.DONE, plan.reason)
        self.assertEqual((link.last.bounces, link.last.gate_out_count, link.last.gate_home_count), (2, 1, 1))
        self.assertEqual((link.last.air_requested, link.last.target_rpm), (0, 0))
        self.assertGreater(pubs["/rc/odom_high_rate"].publish.call_args.args[0].pose.pose.position.x, 0.15)
        self.assertEqual(set(f["stage"] for f in frames),
                         {"WAIT", "NAVIGATE", "DRIBBLE", "LOAD", "AIM", "SHOOT", "DONE"})
        self.assertTrue(any(f["telemetry"]["ready"] == 255 for f in frames))
        self.assertEqual(link.last.gate_rpm, (750, 750))
        self.assertTrue(any(f["telemetry"]["phase"] == "RETURN" for f in frames))
        html = page(load_model(), frames)
        self.assertIn('id="frames"', html)
        self.assertNotIn('src="/app.js"', html)
        self.assertNotIn('href="/style.css"', html)
        REPLAY.write_text(json.dumps(frames, ensure_ascii=False, allow_nan=False), encoding="utf-8")

    def test_read_only(self):
        link = Mock()
        link.receive.return_value = None
        bridge, pubs = make_bridge(link)
        bridge.tick()
        bridge.close()
        link.send.assert_not_called()
        bridge.node.create_subscription.assert_not_called()
        status = json.loads(pubs["/rc/telemetry_json"].publish.call_args.args[0].data)
        self.assertFalse(status["fresh"])
        self.assertIsNone(status["telemetry"])
        self.assertEqual(arguments([]).mode, "replay")
        with redirect_stderr(io.StringIO()):
            for args in (["monitor", "--live"], ["ros", "--live"], ["ros", "--navigate"],
                         ["ros", "--table", "x"], ["replay", "--geometry", "1", "1"]):
                with self.assertRaises(SystemExit):
                    arguments(args)

    def test_cancel_stops_then_releases_link(self):
        link = Mock(session=SimLink.session)
        link.receive.return_value = None
        plan = Mission(link.session, ShotTable(2400, ((3, 600), (5, 900))))
        bridge, _ = make_bridge(link, Controller(plan))
        plan.stop("操作员取消")
        for _ in range(5):
            bridge.tick()
        bridge.close()
        self.assertEqual(link.send.call_count, 3)
        for call in link.send.call_args_list:
            self.assertEqual(call.args, (STOP,))

    def test_offline_page_quotes_text(self):
        value = "</script><script>unexpected</script>"
        self.assertNotIn(value, page(load_model(), [{"reason": value}]))

    def test_ros_velocity(self):
        msg = velocity_msg(CLOCK, 0.1, -0.2, 0.3)
        self.assertAlmostEqual(read_velocity(msg, CLOCK + 5_000_000, 1).captured, 0.995)
        with self.assertRaises(ValueError):
            read_velocity(msg, CLOCK - 1, 1)
        msg.header.frame_id = "map"
        with self.assertRaises(ValueError):
            read_velocity(msg, CLOCK, 1)

    def test_workbench_without_recording_never_binds_robot_link(self):
        with patch("upper.load_recording", return_value=[]), patch("upper.serve") as serve_page, \
                patch("upper.threading"), patch("upper.Link") as link:
            run(arguments([]))
            serve_page.assert_called_once()
            link.assert_not_called()

    def test_web(self):
        state = State("monitor")
        t = Telemetry.unpack((BUILD / "telemetry.bin").read_bytes())
        state.update(t)
        state.update(replace(t, received=t.received + 0.11, tx_seq=t.tx_seq + 1))
        self.assertFalse(state.snapshot(t.received + 0.11)["fresh"])
        with serve(state, 0) as server:
            url = "http://127.0.0.1:" + str(server.server_port)
            try:
                for path in ("/", "/app.js", "/style.css", "/api/state"):
                    with urlopen(url + path, timeout=3) as reply:
                        self.assertEqual(reply.status, 200)
                        body = reply.read()
                        if path == "/":
                            self.assertIn(b'data-source="monitor"', body)
                            self.assertIn(b'id="sceneView"', body)
                            self.assertIn(b'src="/app.js"', body)
                            self.assertNotIn(b"<iframe", body)
                self.assertEqual(json.loads(body)["telemetry"]["mode"], "AUTO")
                for path in ("/api/replay", "/../upper.py"):
                    with self.assertRaises(HTTPError) as error:
                        urlopen(url + path, timeout=3)
                    self.assertEqual(error.exception.code, 404)
                with self.assertRaises(HTTPError) as error:
                    urlopen(Request(url + "/api/state", method="POST"), timeout=3)
                self.assertEqual(error.exception.code, 501)
            finally:
                server.shutdown()
