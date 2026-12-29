"""三全向轮短程里程计。坐标原点和正前方取自第一帧有效反馈。"""
from dataclasses import dataclass
import math

from r3_link import TELEMETRY_TIMEOUT_S, WHEELS_AND_IMU, Telemetry


@dataclass(frozen=True)
class Pose:
    """启动坐标系下的位置和航向（m、rad），车体系下的速度（m/s、rad/s）。"""

    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float


class Odometry:
    """用三轮反馈求车速，用 IMU 的航向变化把位移转到启动坐标系。"""

    def __init__(self, radius_m: float, arm_m: float):
        if not all(math.isfinite(v) and v > 0 for v in (radius_m, arm_m)):
            raise ValueError("轮子半径和车中心到轮心的距离都要填正数，单位米")
        self._rpm_to_mps = radius_m * math.pi / 30
        self._arm_m = arm_m
        self._last: Telemetry | None = None
        self._pose = Pose(0, 0, 0, 0, 0, 0)

    def update(self, t: Telemetry) -> Pose | None:
        """每个新遥测调用一次。断线保留位姿，恢复首帧只更新速度，不补算断档。"""
        if ((t.online & WHEELS_AND_IMU) != WHEELS_AND_IMU or
                len(t.wheels) != 3 or not all(map(math.isfinite, (*t.wheels, t.yaw)))):
            self._last = None
            return None

        last = self._last
        dt_ms = 0
        if last is not None:
            dt_ms = (t.uptime_ms - last.uptime_ms) & 0xFFFFFFFF
            if dt_ms == 0:
                return None  # 同一份控制快照可能被网口发送多次
            if dt_ms >= 0x80000000:
                self._last = None  # 板重启或时间倒退，等下一帧重新定基准
                return None

        # 主板已处理减速比和安装方向，这里只反解 OmniChassis::periodic。
        front, left, right = (rpm * self._rpm_to_mps for rpm in t.wheels)
        spin = (front + left + right) / 3
        vx = (right - left) / math.sqrt(3)
        vy = front - spin
        wz = spin / self._arm_m

        prev = self._pose
        x, y, yaw = prev.x, prev.y, prev.yaw
        dt = dt_ms / 1000
        if last is not None and dt < TELEMETRY_TIMEOUT_S and last.fresh(t.received):
            # IMU 的单圈航向会从 +π 跳到 −π，取短弧的中点投影这段位移。
            turn = math.remainder(t.yaw - last.yaw, math.tau)
            mid = yaw + turn / 2
            dx, dy = (prev.vx + vx) * dt / 2, (prev.vy + vy) * dt / 2
            c, s = math.cos(mid), math.sin(mid)
            x += dx * c - dy * s
            y += dx * s + dy * c
            yaw += turn

        self._last = t
        self._pose = Pose(x, y, yaw, vx, vy, wz)
        return self._pose
