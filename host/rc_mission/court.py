"""R3 离线场地计算。坐标用米，未标 deg 的角度用弧度。这里不发送视觉帧或控制命令。"""
from __future__ import annotations

from dataclasses import dataclass
import math

from .odometry import Pose

G = 9.80665
EPS = 1e-9


def validate(cfg: dict):
    for name in ("field", "robot", "pose"):
        if not isinstance(cfg[name], dict):
            raise ValueError(f"{name} 必须是对象")
        for key, value in cfg[name].items():
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"{name}.{key} 必须是有限数值")
    f, r, p = cfg["field"], cfg["robot"], cfg["pose"]
    if type(cfg["station_radius"]) not in (int, float) or not .5 <= cfg["station_radius"] <= 8:
        raise ValueError("试投半径应在 0.5 到 8 米之间")
    if (cfg["attack"] not in ("left", "right") or type(cfg["margin"]) not in (int, float)
            or not 0 <= cfg["margin"] <= .5):
        raise ValueError("进攻方向或预留量不合适")
    if not (f["length"] == 15 and f["width"] == 8 and 0 < f["fence"] < 1 and
            0 < f["fence_height"] < 1 and 0 < f["board_height"] <= 5 and
            0 < f["line"] < f["arc"] < f["width"] / 2 and
            0 < f["board_offset"] < f["rim_offset"] < f["paint"] < f["length"] / 2 and
            f["rim_offset"] + f["arc"] < f["length"] / 2 and
            .5 <= f["rim_height"] <= 5 and 0 < f["board_bottom"] < f["rim_height"] and
            0 < f["ball_diameter"] < f["rim_diameter"] < f["board_width"] < f["width"]):
        raise ValueError("请检查篮架、线宽、篮球和场地尺寸")
    if not (.15 <= r["guard"] <= .4 and r["guard"] <= r["envelope"] <= .9 and
            .02 <= r["wheel_radius"] <= .2 and .1 <= r["wheel_arm"] <= .4 and
            .5 <= r["height"] <= 2.4 and .2 <= r["release_height"] <= 2.8 and
            max(abs(r["release_forward"]), abs(r["release_left"])) <= .8 and
            5 <= r["pitch_deg"] <= 85 and abs(r["mount_deg"]) <= 180 and abs(p["yaw_deg"]) <= 180 and
            0 <= p["x"] <= f["length"] and 0 <= p["y"] <= f["width"]):
        raise ValueError("请检查底盘、出手高度、仰角和车心位置")
    skills_route(f)


def map_pose(origin: tuple[float, float, float], odom: Pose) -> Pose:
    """已知里程计起点的地图位姿 (x, y, yaw_rad)，将相对位姿转到场地。速度仍用车体系。"""
    x, y, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    return Pose(x + c * odom.x - s * odom.y, y + s * odom.x + c * odom.y,
                yaw + odom.yaw, odom.vx, odom.vy, odom.wz)


def basket(cfg: dict) -> tuple[float, float]:
    f = cfg["field"]
    return (f["length"] - f["rim_offset"] if cfg["attack"] == "right" else f["rim_offset"],
            f["width"] / 2)


@dataclass(frozen=True)
class Placement:
    arc_gap: float        # 护身到三分线外缘。负数表示压线或在两分区
    half_gap: float       # 保守整机包络到进攻侧中线外缘
    wall_gap: float       # 保守整机包络到围栏内沿
    release_x: float
    release_y: float
    distance: float       # 当前出手点到篮圈的水平距离
    error_rad: float | None
    goal_yaw: float | None

    def candidate(self, margin: float) -> bool:
        """静态点位筛选。不能证明出手全过程、运球、计时和命中均合规。"""
        return min(self.arc_gap, self.half_gap, self.wall_gap) > margin + EPS and self.goal_yaw is not None


def placement(cfg: dict, x: float, y: float, yaw: float) -> Placement:
    """区分护身、整机和出手点。篮圈后方的三分线是两段直线。"""
    f, r = cfg["field"], cfg["robot"]
    bx, by = basket(cfg)
    sign = 1 if cfg["attack"] == "right" else -1
    dx, dy = bx - x, by - y
    arc = math.hypot(max(0, sign * dx), dy) - f["arc"] - f["line"] / 2 - r["guard"]
    half = sign * (x - f["length"] / 2) - f["line"] / 2 - r["envelope"]
    wall = min(x, y, f["length"] - x, f["width"] - y) - r["envelope"]

    a, b = r["release_forward"], r["release_left"]
    mount = math.radians(r["mount_deg"])
    px = x + a * math.cos(yaw) - b * math.sin(yaw)
    py = y + a * math.sin(yaw) + b * math.cos(yaw)
    distance = math.hypot(bx - px, by - py)
    error = None if distance < 1e-9 else math.remainder(math.atan2(by - py, bx - px) - yaw - mount, math.tau)

    # 转车时出手点也在绕车心转。把偏移分解到发射轴上，解出能让前向射线经过篮心的车头角。
    radius = math.hypot(dx, dy)
    along = a * math.cos(mount) + b * math.sin(mount)
    side = b * math.cos(mount) - a * math.sin(mount)
    goal = None
    if radius > abs(side) and math.sqrt(radius**2 - side**2) > along:
        goal = math.remainder(math.atan2(dy, dx) - math.asin(side / radius) - mount, math.tau)
    return Placement(arc, half, wall, px, py, distance, error, goal)


def arc_stations(cfg: dict):
    """在同一个车心半径上取点，便于用相同距离比较不同方位的系统误差。"""
    bx, by = basket(cfg)
    sign = 1 if cfg["attack"] == "right" else -1
    radius = cfg["station_radius"]
    for deg in (-55, -30, 0, 30, 55):
        angle = math.radians(deg)
        x, y = bx - sign * radius * math.cos(angle), by + radius * math.sin(angle)
        yaw = placement(cfg, x, y, 0).goal_yaw
        if yaw is not None:
            p = placement(cfg, x, y, yaw)
            if p.candidate(cfg["margin"]):
                yield deg, x, y, yaw, p


def skills_route(f: dict) -> list[tuple[float, float]]:
    """中国技能 V3 图 1，右筐一侧 6 m 区域。西北 45° 斜线与弧线联立求第一点。"""
    mid = f["width"] / 2
    sx = f["length"] - f["paint"]
    a, b = f["paint"] - f["rim_offset"], f["paint"] / 2
    delta = 2 * f["arc"]**2 - (a - b)**2
    if delta <= (a + b)**2:
        raise ValueError("S&E 不在三分弧内，无法按图求交点")
    step = (math.sqrt(delta) - a - b) / 2
    x1, x2 = sx - step, f["length"] - 6 + 1
    if x2 >= x1:
        raise ValueError("场地尺寸不符合技能赛图 1")
    north = [(sx, mid + b), (x1, mid + b + step), (x2, mid + b + step)]
    return north + [(x2, mid)] + [(x, 2 * mid - y) for x, y in reversed(north)] + [north[0]]


def ideal_arc(distance: float, delta_z: float, pitch_deg: float) -> tuple[float, float] | None:
    """静止出手、无空气阻力，返回穿过筐心的初速 m/s 和向下入射角 rad。不是电机转速。"""
    if not (distance > 0 and math.isfinite(distance) and math.isfinite(delta_z) and 0 < pitch_deg < 90):
        return None
    angle = math.radians(pitch_deg)
    drop = distance * math.tan(angle) - delta_z
    if drop <= 0:
        return None
    speed = distance / math.cos(angle) * math.sqrt(G / (2 * drop))
    descent = math.atan(math.tan(angle) - 2 * delta_z / distance)
    return speed, descent
