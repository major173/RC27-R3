"""验证标线、射点、车体坐标变换，以及离线网页与 Python 的计算结果。"""
import json
import math
from pathlib import Path
import shutil
import subprocess
import unittest

from rc_mission.court import arc_stations, basket, ideal_arc, map_pose, placement, skills_route, validate
from rc_mission.odometry import Pose


COURT = Path(__file__).resolve().parents[1] / "host/court"
NODE = shutil.which("node")


class CourtTest(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((COURT / "model.json").read_text(encoding="utf-8"))
        self.field = self.cfg["field"]
        self.robot = self.cfg["robot"]

    def test_line_and_clearance(self):
        # 护身外缘刚好碰到三分线外沿。浮点舍入不能把压线变成可用点。
        for x, y, margin in ((10.475, 4, 0), (10.375, 4, .1), (8.125, 4, 0), (10, 7.3, .1)):
            self.assertFalse(placement(self.cfg, x, y, 0).candidate(margin))
        self.assertTrue(placement(self.cfg, 10.474, 4, 0).candidate(0))
        self.assertFalse(placement(self.cfg, 10.476, 4, 0).candidate(0))
        # 过了篮心后是直段。向端线走不再增加与三分线的间距。
        for y in (.5, 7.5):
            for x in (14, 14.3, 14.8):
                self.assertAlmostEqual(placement(self.cfg, x, y, 0).arc_gap, -.025)

    def test_mirrored_stations(self):
        self.assertEqual(basket(self.cfg), (14, 4))
        right = list(arc_stations(self.cfg))
        self.assertEqual([a for a, *_ in right], [-55, -30, 0, 30, 55])
        self.cfg["attack"] = "left"
        self.assertEqual(basket(self.cfg), (1, 4))
        left = list(arc_stations(self.cfg))
        self.assertEqual(len(left), len(right))
        for (a, x, y, _, r), (b, u, v, _, l) in zip(right, left):
            self.assertEqual(a, b)
            self.assertAlmostEqual(x + u, 15)
            self.assertAlmostEqual(y, v)
            for p in (r, l):
                self.assertTrue(p.candidate(.1))
                self.assertAlmostEqual(p.distance, 3.52)
                self.assertAlmostEqual(p.error_rad, 0)

    def test_offset_launcher(self):
        self.robot.update(release_left=.12, mount_deg=-7)
        p = placement(self.cfg, 10, 3, math.pi/2)
        self.assertAlmostEqual(p.release_x, 9.88)
        self.assertAlmostEqual(p.release_y, 3.28)
        aimed = placement(self.cfg, 10, 3, p.goal_yaw)
        self.assertAlmostEqual(aimed.error_rad, 0)
        axis = p.goal_yaw - math.radians(7)
        self.assertAlmostEqual(aimed.release_x + aimed.distance * math.cos(axis), 14)
        self.assertAlmostEqual(aimed.release_y + aimed.distance * math.sin(axis), 4)
        self.assertIsNone(placement(self.cfg, 14, 4, 0).goal_yaw)

    def test_map_pose(self):
        p = map_pose((3, 4, math.pi/2), Pose(2, 1, -.25, .2, -.1, .4))
        self.assertAlmostEqual(p.x, 2)
        self.assertAlmostEqual(p.y, 6)
        self.assertAlmostEqual(p.yaw, math.pi/2 - .25)
        self.assertEqual((p.vx, p.vy, p.wz), (.2, -.1, .4))

    def test_flight(self):
        # 用独立的飞行时间和落点速度验算反解结果。
        for d, dz, deg in ((3.52, 1.23, 55), (6.75, 1.85, 60), (4, -.2, 45)):
            speed, descent = ideal_arc(d, dz, deg)
            u, v = speed * math.cos(math.radians(deg)), speed * math.sin(math.radians(deg))
            t = d / u
            self.assertAlmostEqual(v*t - .5*9.80665*t*t, dz)
            self.assertGreater(descent, 0)
            self.assertAlmostEqual(math.atan2(9.80665*t-v, u), descent)
        for args in ((0, 1, 55), (1, 2, 45), (3, 1, 90), (math.nan, 0, 55)):
            self.assertIsNone(ideal_arc(*args))

    def test_skills(self):
        path = skills_route(self.field)
        self.assertEqual(len(path), 8)
        self.assertEqual(path[0], path[-1])
        self.assertEqual(path[0], (12.5, 5.25))
        self.assertEqual(path[3], (10, 4))
        self.assertAlmostEqual(math.dist(path[1], basket(self.cfg)), 3.1)
        self.assertAlmostEqual(path[0][0] - path[1][0], path[1][1] - path[0][1])
        for i in range(3):
            self.assertAlmostEqual(path[i][0], path[6-i][0])
            self.assertAlmostEqual(path[i][1] + path[6-i][1], 8)
        with self.assertRaises(ValueError):
            skills_route(self.field | {"arc": 1.0})

    def test_bad_config(self):
        validate(self.cfg)
        for group, key, value in (("robot", "guard", 1), ("robot", "pitch_deg", 90),
                                  ("field", "arc", 5), ("field", "ball_diameter", .5),
                                  ("field", "board_height", -1), ("robot", "mount_deg", 200),
                                  ("pose", "x", -1), ("pose", "yaw_deg", math.nan)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(self.cfg | {group: self.cfg[group] | {key: value}})

    @unittest.skipUnless(NODE, "安装 Node 后可检查网页几何计算")
    def test_import_model(self):
        script = """
            const g = require('./geometry.js'), cfg = require('./model.json');
            const bad = [{units:'mm'}, {pose:null}, {robot:{...cfg.robot, guard:'0.4'}},
                         {field:{...cfg.field, arc:1}}, {field:{...cfg.field, line:.04}},
                         {attack:'east'}, {margin:NaN}];
            const valid = v => g.validModel({...cfg,...v},cfg.field);
            console.log(JSON.stringify([valid({}),bad.some(valid)]));
        """
        result = subprocess.check_output([NODE, "-e", script], cwd=COURT, timeout=10)
        self.assertEqual(json.loads(result), [True, False])

    @unittest.skipUnless(NODE, "安装 Node 后可检查网页几何计算")
    def test_web_crossing(self):
        script = """
            const g = require('./geometry.js'), cfg = require('./model.json');
            const m = g.placement(cfg, cfg.pose), f = g.flight(cfg, m.d);
            const cross = (s, error=0) => g.crossing(cfg, {...m,error}, s);
            console.log(JSON.stringify([cross(f.speed),cross(f.speed*1.01),cross(f.speed,.05),
                                        cross(1), g.stations({...cfg,station_radius:3.5})]));
        """
        hit, fast, right, low, points = json.loads(
            subprocess.check_output([NODE, "-e", script], cwd=COURT, timeout=10))
        self.assertAlmostEqual(hit["depth"], 0)
        self.assertAlmostEqual(hit["left"], 0)
        self.assertGreater(fast["depth"], 0)
        self.assertLess(right["left"], 0)
        self.assertIsNone(low)
        self.assertEqual(points, [])

    @unittest.skipUnless(NODE, "安装 Node 后可检查网页几何计算")
    def test_web_geometry(self):
        script = """
            const g = require('./geometry.js'), cfg = require('./model.json');
            cfg.robot.release_left = 0.12;
            cfg.robot.mount_deg = -7;
            const p = g.placement(cfg, {x:10, y:3, yaw_deg:90});
            const f = g.flight(cfg, p.d);
            const touch = g.placement({...cfg, margin:0}, {x:10.475, y:4, yaw_deg:0});
            const route = g.route(cfg, [{x:3,y:4}, {x:8,y:4}], [{x:5,y:4.5,radius:0.2}]);
            const table = {hoop_mm:2400, points:[[3,600],[5,900]]};
            const rpm = [[2.4,4], [3.05,4], [2.4,6], [2.4,5+1e-14]].map(([h,d]) => g.lookup(table,h,d));
            console.log(JSON.stringify({p, f, touch, route, rpm, path:g.skills(cfg.field)}));
        """
        data = json.loads(subprocess.check_output([NODE, "-e", script], cwd=COURT, timeout=10))
        self.robot.update(release_left=.12, mount_deg=-7)
        p = placement(self.cfg, 10, 3, math.pi/2)
        v, angle = ideal_arc(p.distance, 1.23, 55)
        for key, expected in (("d", p.distance), ("goal", p.goal_yaw), ("error", p.error_rad),
                              ("arc", p.arc_gap), ("half", p.half_gap), ("wall", p.wall_gap)):
            self.assertAlmostEqual(data["p"][key], expected)
        self.assertAlmostEqual(data["f"]["speed"], v)
        self.assertAlmostEqual(data["f"]["descent"], angle)
        self.assertFalse(data["touch"]["candidate"])
        for point, (x, y) in zip(data["path"], skills_route(self.field), strict=True):
            self.assertAlmostEqual(point["x"], x)
            self.assertAlmostEqual(point["y"], y)
        # 障碍在路径中间，两端均安全也会撞。跨篮高、超出标定区间都没有转速。
        self.assertAlmostEqual(data["route"]["gap"], -.3)
        self.assertEqual(data["rpm"], [750, None, None, 900])
