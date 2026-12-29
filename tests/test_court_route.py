"""网页整段扫掠测试，并核对篮架禁区与真实导出的 PGM 像素边界。"""
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from rc_mission.court_map import write_map


COURT = Path(__file__).resolve().parents[1] / "host/court"
NODE = shutil.which("node")


@unittest.skipUnless(NODE, "安装 Node 后可检查网页路径")
class CourtRouteTest(unittest.TestCase):
    def evaluate(self, script):
        setup = "const g = require('./geometry.js'), cfg = require('./model.json');"
        return json.loads(subprocess.check_output([NODE, "-e", setup + script], cwd=COURT, timeout=10))

    def test_swept_clearance(self):
        gaps = self.evaluate("""
            const zones = g.basketZones(cfg.field);
            const gap = (ax, ay, bx, by, z=zones, obs=[]) =>
                g.route(cfg, [{x:ax, y:ay}, {x:bx, y:by}], obs, z).gap;
            console.log(JSON.stringify([
                gap(.85, 2.3, .85, 5.7, []), gap(.85, 2.3, .85, 5.7),
                gap(1.35, 5.8, 2.15, 5), gap(1.55, 5.3, 1.55, 5.3),
                gap(1.85, 2, 1.85, 5), gap(13.25, 4, 12, 4),
                gap(4, 4, 10, 4, zones, [{x:7, y:5, radius:.3}]),
            ]));
        """)
        # 无篮架、整段穿过、斜掠角点、原地、相切、右侧端点、圆障碍。
        expected = [.25, -.6, 2**-.5 - .6, -.1, 0, -.1, .1]
        self.assertEqual(len(gaps), len(expected))
        for gap, target in zip(gaps, expected):
            self.assertAlmostEqual(gap, target)

    def test_zones_match_nav_map(self):
        cases = [{}, {"rim_offset": 1.001, "board_width": 1.801}, {"board_offset": 1.31}]
        zones = self.evaluate("console.log(JSON.stringify(" + json.dumps(cases) +
                              ".map(c => g.basketZones({...cfg.field, ...c}))));")
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            for changes, pair in zip(cases, zones, strict=True):
                config = json.loads((COURT / "model.json").read_text(encoding="utf-8"))
                config["field"].update(changes)
                write_map(folder, config)
                pgm = (folder / "court-tall.pgm").read_bytes().split(b"\n", 3)[3]
                # 608×328，左下围栏内沿外有四格。用每行实测占用格数反推矩形。
                cuts = [pgm[row * 608 + 4:row * 608 + 604].count(0) for row in range(4, 324)]
                w = max(cuts) * .025 / 2
                h = sum(cut > 0 for cut in cuts) * .025
                for zone, x in zip(pair, (0, 15-w), strict=True):
                    for key, value in dict(x=x, y=(8-h)/2, w=w, h=h).items():
                        self.assertAlmostEqual(zone[key], value)
