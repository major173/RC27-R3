"""在空目录验证交付文件，不依赖 build 里的旧模型。"""
import csv
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZipFile

from field import ASSETS, FILES, generate


class FieldExportTest(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((ASSETS / "model.json").read_text(encoding="utf-8"))

    def test_offline_package(self):
        self.cfg["assumptions"]["note"] = "</script><script>example</script>"
        self.cfg["pose"]["yaw_deg"] = 31.5
        with TemporaryDirectory() as temp:
            out = Path(temp)
            (out / "private.log").write_text("omit", encoding="ascii")
            with ZipFile(generate(self.cfg, out)) as package:
                self.assertEqual(set(package.namelist()), {*FILES, "README.md"})
                self.assertIsNone(package.testzip())
                self.assertEqual(json.loads(package.read("parameters.json")), self.cfg)
                for page in ("R3-court.html", "R3-3D.html"):
                    html = package.read(page).decode()
                    for token in ("<script src=", "/*APP*/", "/*STYLE*/", "/*GEOMETRY*/",
                                  "MODEL_JSON", "SHOT_COLUMNS_JSON", "__MESH__", "__MODEL__", "<script>example"):
                        self.assertNotIn(token, html)
                    self.assertIn('"yaw_deg": 31.5', html)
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

    def test_invalid_parameters_before_write(self):
        with TemporaryDirectory() as temp:
            out = Path(temp) / "scene"
            for bad in ({"station_radius": 0}, {"margin": True}, {"attack": "north"},
                        {"field": self.cfg["field"] | {"length": 1e9}}):
                with self.assertRaises(ValueError):
                    generate(self.cfg | bad, out)
            self.assertFalse(out.exists())
