"""直接检查导出的 OBJ 面、坐标系和材质，不依赖 3D 查看器。"""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from rc_mission.court_obj import write_obj


MODEL = Path(__file__).resolve().parents[1] / "host/court/model.json"


class CourtObjTest(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(MODEL.read_text(encoding="utf-8"))

    def export(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp) / "scene"
            write_obj(folder, self.config)
            obj = (folder / "R3-court.obj").read_text(encoding="utf-8")
            mtl = (folder / "R3-court.mtl").read_text(encoding="utf-8")
        mats = {s.split()[1] for s in mtl.splitlines() if s.startswith("newmtl ")}
        self.assertIn("mtllib R3-court.mtl", obj)
        self.materials = {}
        groups, vertices = {}, []
        for line in obj.splitlines():
            key, *args = line.split()
            if key == "g":
                self.assertTrue(args[0].isascii())
                group = groups.setdefault(args[0], [])
                colors = self.materials.setdefault(args[0], set())
            elif key == "usemtl":
                self.assertIn(args[0], mats)
                colors.add(args[0])
            elif key == "v":
                v = tuple(map(float, args))
                self.assertTrue(all(map(math.isfinite, v)))
                vertices.append(v)
            elif key == "f":
                ids = list(map(int, args))
                self.assertTrue(1 <= min(ids) and max(ids) <= len(vertices))
                self.assertEqual(len(set(ids)), len(ids))
                face = [vertices[i-1] for i in ids]
                a, b, c = face[:3]
                u = [x-y for x, y in zip(b, a)]
                v = [x-y for x, y in zip(c, a)]
                self.assertTrue(any(u[i]*v[i-1] != u[i-1]*v[i] for i in range(3)))
                group.append(face)
        return groups

    def test_field(self):
        groups = self.export()
        field = self.config["field"]
        length, width = field["length"], field["width"]
        for group in ("Boundary", "Lines_West", "Lines_East"):
            for face in groups[group]:
                self.assertTrue(all(0 <= x <= length and 0 <= y <= width for x, y, z in face))
                # 线带背面朝下，俯视的多边形有向面积必须为正。
                area = sum(a[0]*b[1] - a[1]*b[0] for a, b in zip(face, face[1:]+face[:1]))
                self.assertGreater(area, 0)
        for side, rim in (("West", field["rim_offset"]), ("East", length-field["rim_offset"])):
            self.assertAlmostEqual(max(p[2] for face in groups["Rim_"+side] for p in face),
                                   field["rim_height"], places=5)
            # 两段直线和限制区之后是三分弧。只选有斜边的四边形。
            arc = [face for face in groups["Lines_"+side]
                   if len({p[0] for p in face}) > 2]
            self.assertTrue(arc)
            for face in arc:
                for x, y, _ in face:
                    delta = abs(math.hypot(x-rim, y-width/2) - field["arc"])
                    self.assertAlmostEqual(delta, field["line"]/2, places=5)

    def test_guard(self):
        self.config["pose"] = dict(x=7.5, y=4.0, yaw_deg=23)
        for side, color, radius in (("right", "Blue", .4), ("left", "Red", .38)):
            self.config["attack"] = side
            self.config["robot"]["guard"] = radius
            guard = [p for face in self.export()["R3_Guard"] for p in face]
            self.assertEqual(self.materials["R3_Guard"], {color})
            self.assertAlmostEqual(max(math.hypot(x-7.5, y-4) for x, y, _ in guard), radius, places=5)
            levels = [z for x, y, z in guard]
            self.assertAlmostEqual(min(levels), .04)
            self.assertAlmostEqual(max(levels) - min(levels), .30)

    def test_pose(self):
        self.config["pose"] = dict(x=3.5, y=5.5, yaw_deg=90)
        groups = self.export()
        b = self.config["robot"]
        for name, angle in (("Front", 90), ("Left", 210), ("Right", -30)):
            wheel = groups["R3_Wheel_"+name]
            hub = wheel[0] + wheel[1]
            for axis, trig, origin in ((0, math.cos, 3.5), (1, math.sin, 5.5)):
                center = sum(v[axis] for v in hub) / len(hub)
                self.assertAlmostEqual(center, origin+b["wheel_arm"]*trig(math.radians(angle)), places=5)
            self.assertAlmostEqual(min(p[2] for face in wheel for p in face), 0, places=5)
            # 三个轮架都必须伸到底板下表面。
            self.assertGreaterEqual(max(p[2] for face in wheel for p in face),
                                    min(p[2] for face in groups["R3_Chassis"] for p in face))
        ball = [p for face in groups["R3_Ball"] for p in face]
        for axis, expected in enumerate((3.5-b["release_left"], 5.5+b["release_forward"], b["release_height"])):
            extremes = [p[axis] for p in ball]
            self.assertAlmostEqual((min(extremes)+max(extremes))/2, expected, places=5)
