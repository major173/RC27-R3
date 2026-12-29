"""把 court_obj 的 OBJ 按零件打包。浏览器复用这组顶点，改参数时只做局部变换。"""
from base64 import b64encode
from math import cos, radians, sin
from pathlib import Path
from struct import Struct


POINT = Struct("<3f")
FACE = Struct("<4H")  # 三个组内顶点索引及材质号


def _local(group: str, point: tuple, cfg: dict) -> tuple:
    """去掉初始车身位姿。导轨还需去掉初始出手位置、水平安装角和仰角。"""
    if not group.startswith("R3_"):
        return point
    p, r = cfg["pose"], cfg["robot"]
    x, y, z = point
    yaw = radians(p["yaw_deg"])
    dx, dy = x - p["x"], y - p["y"]
    x, y = dx*cos(yaw) + dy*sin(yaw), dy*cos(yaw) - dx*sin(yaw)
    if group == "R3_Launcher":
        dx, dy, z = x - r["release_forward"], y - r["release_left"], z - r["release_height"]
        a, t = radians(r["mount_deg"]), radians(r["pitch_deg"])
        x, y = dx*cos(a) + dy*sin(a), dy*cos(a) - dx*sin(a)
        x, z = x*cos(t) + z*sin(t), z*cos(t) - x*sin(t)
    return x, y, z


def scene_data(folder: Path, config: dict) -> dict:
    """只读本工程导出的凸面 OBJ，先调用 write_obj。"""
    colors = {}
    for line in (folder / "R3-court.mtl").read_text(encoding="utf-8").splitlines():
        if line.startswith("newmtl "):
            name = line.split()[1]
        elif line.startswith("Kd "):
            colors[name] = [round(float(c) * 255) for c in line.split()[1:]]
    materials = list(colors)
    groups = {}
    offset = 1  # OBJ 顶点从 1 开始，组与组之间不共享顶点
    for line in (folder / "R3-court.obj").read_text(encoding="utf-8").splitlines():
        if line.startswith("g "):
            group = line.split()[1]
            points, faces = bytearray(), bytearray()
            groups[group] = (points, faces)
            start = offset
        elif line.startswith("v "):
            point = tuple(map(float, line.split()[1:]))
            points.extend(POINT.pack(*_local(group, point, config)))
            offset += 1
        elif line.startswith("usemtl "):
            material = materials.index(line.split()[1])
        elif line.startswith("f "):
            face = [int(i) - start for i in line.split()[1:]]
            if min(face) < 0 or max(face) >= offset - start:
                raise ValueError("模型引用了本组之外的顶点")
            for b, c in zip(face[1:], face[2:]):
                faces.extend(FACE.pack(face[0], b, c, material))
    if not groups or any(not faces for _, faces in groups.values()):
        raise ValueError("场地模型缺少可绘制的三角面")
    return {
        "robot": config["robot"], "field": config["field"], "colors": colors,
        "groups": {name: [b64encode(raw).decode("ascii") for raw in pair]
                   for name, pair in groups.items()},
    }
