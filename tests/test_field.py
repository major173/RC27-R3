"""在空目录验证交付文件，不依赖 build 里的旧模型。"""
import csv
import io
import json
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from zipfile import ZipFile

from field import ASSETS, FILES, generate, main
from rc_mission.workbench import load_recording, scripts


class FieldExportTest(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((ASSETS / "model.json").read_text(encoding="utf-8"))

    def test_offline_package(self):
        self.cfg["assumptions"]["note"] = "</script><script>example</script>"
        self.cfg["pose"]["yaw_deg"] = 31.5
        with TemporaryDirectory() as temp:
            out = Path(temp)
            (out / "private.log").write_text("omit", encoding="ascii")
            with ZipFile(generate(self.cfg, out, frames=[])) as package:
                self.assertEqual(set(package.namelist()), {*FILES, "README.md"})
                self.assertIsNone(package.testzip())
                self.assertEqual(json.loads(package.read("parameters.json")), self.cfg)
                self.assertEqual([p for p in package.namelist() if p.endswith(".html")], ["index.html"])
                html = package.read("index.html").decode()
                for token in ("<script src=", 'rel="stylesheet"', "<iframe", "{{DATA}}", "<script>example"):
                    self.assertNotIn(token, html)
                self.assertEqual(re.findall(r'<a href="#(\w+)"', html),
                                 ["shoot", "route", "skills", "scene", "replay", "monitor"])
                ids = re.findall(r' id="([\w-]+)"', html.split('<script type=')[0])
                self.assertEqual(len(ids), len(set(ids)))
                data = dict(re.findall(r'<script type="application/json" id="(\w+)">(.*?)</script>', html))
                self.assertEqual(json.loads(data["model"]), self.cfg)
                self.assertEqual(json.loads(data["frames"]), [])
                self.assertIn("R3_Guard", json.loads(data["mesh"])["groups"])
                self.assertIn(b"R3_Guard", package.read("R3-court.obj"))
                shots = list(csv.DictReader(io.StringIO(package.read("shot_points.csv").decode("utf-8-sig"))))
                self.assertEqual(len(shots), 5)
                self.assertEqual({row["出手距筐_m"] for row in shots}, {"3.52"})
                for row in shots:
                    self.assertEqual(row["仰角_deg"], "55.0")
                    for key in ("标定表_rpm", "目标_rpm", "A实测_rpm", "B实测_rpm", "球速_m_s", "备注"):
                        self.assertEqual(row[key], "")
                path = list(csv.reader(io.StringIO(package.read("skills_route.csv").decode("utf-8-sig"))))
                self.assertEqual(len(path), 9)
                self.assertEqual(path[1][:3], path[-1][:3])

    def test_missing_or_unfinished_replay(self):
        with TemporaryDirectory() as temp:
            path = Path(temp) / "mission.json"
            self.assertEqual(load_recording(path), [])
            for text in ('[{"ms":', '{}', '[null]', '[{"ms":NaN}]'):
                path.write_text(text, encoding="utf-8")
                self.assertEqual(load_recording(path), [])

    def test_open_only_updates_html(self):
        with TemporaryDirectory() as temp, patch("field.webbrowser.open") as launch, \
                patch("sys.argv", ["field.py", "--open", "--out", temp]), patch("builtins.print"):
            out = Path(temp)
            csv_file = out / "shot_points.csv"
            csv_file.write_bytes(b"measurements")
            main()
            launch.assert_called_once_with((out / "index.html").resolve().as_uri())
            self.assertEqual(csv_file.read_bytes(), b"measurements")
            self.assertEqual({p.name for p in out.iterdir()}, {"index.html", "shot_points.csv"})

    @unittest.skipUnless(shutil.which("node"), "安装 Node 后可检查工作台脚本")
    def test_combined_script_syntax(self):
        subprocess.run(["node", "--check"], input=scripts().encode(), check=True, timeout=10)

    def test_invalid_parameters_before_write(self):
        with TemporaryDirectory() as temp:
            out = Path(temp) / "scene"
            for bad in ({"station_radius": 0}, {"margin": True}, {"attack": "north"},
                        {"field": self.cfg["field"] | {"length": 1e9}}):
                with self.assertRaises(ValueError):
                    generate(self.cfg | bad, out)
            self.assertFalse(out.exists())
