"""从文件重新读 Nav2 底图，按场地坐标核对白线、围栏和篮架投影。"""
import json
import math
from pathlib import Path
import tempfile
import unittest

from rc_mission.court_map import write_map


MODEL = Path(__file__).resolve().parents[1] / "host/court/model.json"


class CourtMapTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.model = json.loads(MODEL.read_text(encoding="utf-8"))
        write_map(self.folder, self.model)

    def load(self, name):
        lines = (self.folder / f"{name}.yaml").read_text(encoding="ascii").splitlines()
        meta = dict(line.split(": ", 1) for line in lines)
        self.assertEqual(meta["image"], f"{name}.pgm")
        self.assertEqual((meta["negate"], meta["mode"]), ("0", "trinary"))
        origin = json.loads(meta["origin"])
        resolution = float(meta["resolution"])
        self.assertEqual(origin, [-0.1, -0.1, 0])
        self.assertEqual(resolution, 0.025)
        data = (self.folder / meta["image"]).read_bytes()
        magic, size, maximum, pixels = data.split(b"\n", 3)
        self.assertEqual((magic, maximum), (b"P5", b"255"))
        width, height = map(int, size.split())
        self.assertEqual((width, height), (608, 328))
        self.assertEqual(len(pixels), width * height)
        self.assertEqual(set(pixels), {0, 127, 254})
        self.assertLess(1 - 254 / 255, float(meta["free_thresh"]))
        self.assertLess(float(meta["free_thresh"]), 1 - 127 / 255)
        self.assertLess(1 - 127 / 255, float(meta["occupied_thresh"]))
        self.assertLess(float(meta["occupied_thresh"]), 1)

        def pixel(x, y):
            col = math.floor((x - origin[0]) / resolution)
            row = height - 1 - math.floor((y - origin[1]) / resolution)
            return pixels[row * width + col]

        return pixel, pixels.count(254)

    def test_court(self):
        pixel, free = self.load("court")
        self.assertEqual(free, 600 * 320)
        for x, y in ((-0.06, 4), (15.06, 4), (7.5, -0.06), (7.5, 8.06)):
            self.assertEqual(pixel(x, y), 127)
        for x, y in ((-0.04, 4), (15.01, 4), (7.5, -0.01), (7.5, 8.04)):
            self.assertEqual(pixel(x, y), 0)
        for x, y in ((0.01, 0.01), (14.99, 7.99), (7.5, 4), (4.1, 4), (1, 4)):
            self.assertEqual(pixel(x, y), 254)

    def test_tall_robot(self):
        pixel, free = self.load("court-tall")
        self.assertEqual(free, 600 * 320 - 2 * 50 * 72)
        for x in (0.01, 1.24, 13.76, 14.99):
            for y in (3.11, 4.89):
                self.assertEqual(pixel(x, y), 0)
            for y in (3.09, 4.91):
                self.assertEqual(pixel(x, y), 254)
        for x in (1.26, 13.74):
            self.assertEqual(pixel(x, 4), 254)

    def test_rim_depth_rounds_outward(self):
        self.model["field"]["rim_offset"] = 1.001
        write_map(self.folder, self.model)
        pixel, _ = self.load("court-tall")
        self.assertEqual(pixel(1.26, 4), 0)
        self.assertEqual(pixel(1.28, 4), 254)
