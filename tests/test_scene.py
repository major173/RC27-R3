"""核对首次载入和改参数后的三维几何。"""
from base64 import b64decode
import json
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest

from rc_mission.court import placement
from rc_mission.court_obj import write_obj
from rc_mission.court_view import FACE, POINT, scene_data


COURT = Path(__file__).resolve().parents[1] / "host/court"
NODE = shutil.which("node")


class SceneTest(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((COURT / "model.json").read_text(encoding="utf-8"))
        self.cfg["pose"].update(yaw_deg=32)
        self.cfg["robot"].update(mount_deg=-5, release_left=.07)
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write_obj(folder, self.cfg)
            self.mesh = scene_data(folder, self.cfg)
            self.original = [tuple(map(float, s.split()[1:])) for s in
                             (folder / "R3-court.obj").read_text(encoding="utf-8").splitlines()
                             if s.startswith("v ")]

    def test_mesh(self):
        count = 0
        for points, faces in self.mesh["groups"].values():
            n = len(b64decode(points)) // POINT.size
            count += n
            for a, b, c, material in FACE.iter_unpack(b64decode(faces)):
                self.assertLess(max(a, b, c), n)
                self.assertLess(material, len(self.mesh["colors"]))
        self.assertEqual(count, len(self.original))

    @unittest.skipUnless(NODE, "安装 Node 后可检查三维几何联动")
    def test_live_parameters(self):
        script = """
            const Court = require('./geometry.js');
            const {unpack, transform, bake} = require('./viewer.js');
            const {data,cfg,original} = JSON.parse(require('fs').readFileSync(0,'utf8'));
            const mesh = unpack(data);
            function points(cfg) {
                const map = transform(mesh,cfg), out = {};
                for (const {name,points:p} of mesh.groups) {
                    out[name] = [];
                    for (let i=0; i<p.length; i+=3) out[name].push(map(name,p[i],p[i+1],p[i+2]));
                }
                return out;
            }
            const first = Object.values(points(cfg)).flat().flat();
            const raw = original.flat();
            const error = Math.max(...first.map((x,i)=>Math.abs(x-raw[i])));
            const start = bake(mesh,cfg);
            cfg.attack='left';
            Object.assign(cfg.field,{rim_height:3.05,board_bottom:2.90,rim_offset:1.11,arc:3.2});
            Object.assign(cfg.robot,{guard:.37,height:1.64,wheel_radius:.09,wheel_arm:.27,
                                     mount_deg:13,pitch_deg:65,release_height:1.32});
            cfg.pose={x:5,y:3,yaw_deg:0};
            cfg.pose.yaw_deg=Court.deg(Court.placement(cfg,cfg.pose).goal);
            const moved=points(cfg), m=bake(mesh,cfg);
            const levels=name=>moved[name].map(p=>p[2]);
            const bounds=arr=>[Math.min(...arr),Math.max(...arr)];
            const ball=[0,1,2].map(i=>bounds(moved.R3_Ball.map(p=>p[i])).reduce((a,b)=>(a+b)/2));
            console.log(JSON.stringify({cfg,error,ball,flat:start.solid===start.data.length/10,
                arc:m.data.length/10>m.solid,valid:m.data.every(Number.isFinite),
                guard:Math.max(...moved.R3_Guard.map(([x,y])=>Math.hypot(x-5,y-3))),
                hoop:Math.max(...levels('Rim_West')),
                line:Math.max(...moved.Lines_West.map(p=>p[0])),
                wheel:Math.min(...levels('R3_Wheel_Left'))}));
        """
        result = json.loads(subprocess.check_output(
            [NODE, "-e", script], cwd=COURT, timeout=10, text=True,
            input=json.dumps(dict(data=self.mesh, cfg=self.cfg, original=self.original))))
        self.assertLess(result["error"], 1e-5)
        self.assertTrue(result["flat"] and result["arc"] and result["valid"])
        self.assertAlmostEqual(result["guard"], .37, places=5)
        self.assertAlmostEqual(result["hoop"], 3.05, places=5)
        self.assertAlmostEqual(result["line"], 1.11 + 3.2 + .025, places=5)
        self.assertAlmostEqual(result["wheel"], 0, places=5)
        cfg = result["cfg"]
        aim = placement(cfg, 5, 3, 0).goal_yaw
        shot = placement(cfg, 5, 3, aim)
        for actual, expected in zip(result["ball"], [shot.release_x, shot.release_y, 1.32], strict=True):
            self.assertAlmostEqual(actual, expected, places=5)
