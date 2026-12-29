"""把 R3 的 OBJ、MTL 和预览相机参数打包到一个离线网页里。"""
from base64 import b64encode
import json
from pathlib import Path
from struct import Struct


TEMPLATE = Path(__file__).resolve().parents[1] / "court/viewer.html"
VERTEX = Struct("<6f4B")  # 坐标、面法线、RGB 和地板标记，布局与网页的着色器一致


def _mesh(folder: Path) -> str:
    """只读 court_obj 导出的实色材质和凸多边形，保留面的顶点绕序。"""
    colors = {}
    for line in (folder / "R3-court.mtl").read_text(encoding="utf-8").splitlines():
        if line.startswith("newmtl "):
            name = line.split()[1]
        elif line.startswith("Kd "):
            colors[name] = tuple(round(float(c) * 255) for c in line.split()[1:])

    points = []
    data = bytearray()
    for line in (folder / "R3-court.obj").read_text(encoding="utf-8").splitlines():
        if line.startswith("v "):
            points.append(tuple(map(float, line.split()[1:])))
        elif line.startswith("usemtl "):
            material = line.split()[1]
            color = colors[material]
        elif line.startswith("f "):
            face = [points[int(i) - 1] for i in line.split()[1:]]
            a = face[0]
            for b, c in zip(face[1:], face[2:]):
                u, v, w = (q - p for p, q in zip(a, b))
                x, y, z = (q - p for p, q in zip(a, c))
                normal = (v*z - w*y, w*x - u*z, u*y - v*x)
                for p in (a, b, c):
                    data.extend(VERTEX.pack(*p, *normal, *color, material == "Maple"))
    if not data:
        raise ValueError("场地模型没有可绘制的三角面")
    return b64encode(data).decode("ascii")


def write_viewer(folder: Path, config: dict) -> None:
    """在 write_obj 之后调用。生成的 HTML 可以脱离 OBJ 和网络单独打开。"""
    page = TEMPLATE.read_text(encoding="utf-8")
    model = json.dumps(config, ensure_ascii=False, allow_nan=False).replace("<", r"\u003c")
    page = page.replace("__MESH__", _mesh(folder)).replace("__MODEL__", model)
    (folder / "R3-3D.html").write_text(page, encoding="utf-8")
