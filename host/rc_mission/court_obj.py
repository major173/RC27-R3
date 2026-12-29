"""把场地和 R3 示意装配导出为米制、Z 向上的 Wavefront OBJ。"""
from math import cos, dist, pi, radians, sin, sqrt, tau
from pathlib import Path


COLORS = {
    "Maple": "DEA463", "Stripe": "FFFFF2", "Blue": "397CB7", "Red": "D15046",
    "Board": "96BCD0", "Orange": "F86813", "Steel": "395266", "Alloy": "BCCBD2",
    "Tire": "202C35", "Teal": "108A88", "Gold": "FAC553",
}


def _offset(p, d, scale=1):
    return tuple(a + b * scale for a, b in zip(p, d))


class _Model:
    def __init__(self):
        self.lines = [
            "# metres, Z up. Origin at the inside southwest corner of the fence.",
            "# Schematic preview only. Validate rim offset, board and robot against measurements.",
            "# Frame, guard, wheels, ball release and mechanism details are illustrative, not CAD.",
            "mtllib R3-court.mtl",
        ]
        self.count = 0
        self.frame(0, 0, 0)

    def frame(self, x, y, yaw):
        self.x, self.y, self.c, self.s = x, y, cos(yaw), sin(yaw)

    def group(self, name):
        self.lines.append(f"g {name}")

    def mesh(self, color, vertices, faces):
        self.lines.append(f"usemtl {color}")
        for x, y, z in vertices:
            u = self.x + self.c * x - self.s * y
            v = self.y + self.s * x + self.c * y
            self.lines.append(f"v {u:.6f} {v:.6f} {z:.6f}")
        for face in faces:
            self.lines.append("f " + " ".join(str(self.count + i + 1) for i in face))
        self.count += len(vertices)

    def prism(self, color, bottom, top):
        n = len(bottom)
        faces = [range(n - 1, -1, -1), range(n, n * 2)]
        for i in range(n):
            j = (i + 1) % n
            faces.append((i, j, j + n, i + n))
        self.mesh(color, bottom + top, faces)

    def box(self, color, x, y, z, dx, dy, dz):
        rect = [(x + i * dx / 2, y + j * dy / 2, z - dz / 2)
                for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        self.prism(color, rect, [(a, b, c + dz) for a, b, c in rect])

    def stripe(self, x, y, width, height, color="Stripe"):
        self.mesh(color, [(x, y, .001), (x + width, y, .001), (x + width, y + height, .001),
                          (x, y + height, .001)], [(0, 1, 2, 3)])

    def rod(self, color, a, b, radius, sides=10):
        # 两端同向绕轴排列。四边形截面按半边长输入，用作铝型材。
        length = dist(a, b)
        if length < 1e-6:
            return
        x, y, z = ((q - p) / length for p, q in zip(a, b))
        h = sqrt(x * x + y * y)
        u = (-y / h, x / h, 0) if h else (1, 0, 0)
        v = (-z * u[1], z * u[0], h)
        r = radius * sqrt(2) if sides == 4 else radius
        angles = [(i + (0.5 if sides == 4 else 0)) * tau / sides for i in range(sides)]
        ring = [_offset(tuple(cos(t) * r * k for k in u), v, sin(t) * r) for t in angles]
        self.prism(color, [_offset(a, p) for p in ring], [_offset(b, p) for p in ring])

    def chain(self, color, points, radius, sides=8):
        for a, b in zip(points, points[1:]):
            self.rod(color, a, b, radius, sides)


def _lines(m, f, side, color):
    """半场局部坐标原点在端线中点，沿 +X 指向中线。线宽沿中心线平分。"""
    h, k, a = f["line"] / 2, f["paint"] / 2, f["arc"]
    x0 = f["rim_offset"]
    m.group(f"Lines_{side}")

    # 白线延伸至围栏内沿。相邻色块和线带共边，转角不叠面。
    m.stripe(0, h-k, 2*k-h, 2*k-2*h, color)
    for y in (-k, k):
        m.stripe(0, y-h, 2*k-h, 2*h)
    m.stripe(2*k-h, -k-h, 2*h, 2*k+2*h)
    for y in (-a, a):
        m.stripe(0, y-h, x0, 2*h)
    arc = []
    for i in range(81):
        t = pi * (i / 80 - .5)
        arc.extend((x0 + r*cos(t), r*sin(t), .001) for r in (a-h, a+h))
    m.mesh("Stripe", arc, [(i, i+1, i+3, i+2) for i in range(0, len(arc)-2, 2)])


def _basket(m, f, side, color):
    x, w, h, z = f["board_offset"], f["board_width"], f["board_height"], f["board_bottom"]
    r, cx, top = f["rim_diameter"]/2 + .01, f["rim_offset"], f["rim_height"]
    m.group(f"Support_{side}")
    m.box(color, -.31, 0, (z+.4)/2, .22, .28, z+.4)
    m.box("Steel", (x-.35)/2, 0, z+.4, x+.27, .17, .14)
    m.box("Board", x-.02, 0, z+h/2, .04, w, h)
    for y in (.015-w/2, w/2-.015):
        m.box("Stripe", x, y, z+h/2, .05, .03, h-.06)
    for level in (z+.015, z+h-.015):
        m.box("Stripe", x, 0, level, .05, w, .03)
    m.chain("Stripe", [(x+.005, y, top+dz) for y, dz in
                       ((-.29, 0), (-.29, .45), (.29, .45), (.29, 0), (-.29, 0))], .012, 4)
    m.group(f"Rim_{side}")
    if cx-r > x:
        m.box("Orange", (cx-r+x)/2, 0, top-.01, cx-r-x, .06, .02)
    m.chain("Orange", [(cx+r*cos(i*tau/64), r*sin(i*tau/64), top-.01) for i in range(65)], .01)
    for i in range(12):
        t = i*tau/12
        for d in (-.35, .35):
            m.rod("Stripe", (cx+r*cos(t), r*sin(t), top-.02),
                  (cx+.15*cos(t+d), .15*sin(t+d), top-.41), .0025, 5)


def _guard(m, radius, color):
    """用开架表示护身的外廓，保留轮子视野。尺寸不代表实车板材和开孔。"""
    m.group("R3_Guard")
    # 环的截面按外下、外上、内上、内下排列，径向最外点正好落在护身半径上。
    n = 48
    for z in (.04, .34-.024):
        section = ((radius, z), (radius, z+.024), (radius-.022, z+.024), (radius-.022, z))
        vertices = [(r*cos(i*tau/n), r*sin(i*tau/n), h) for i in range(n) for r, h in section]
        faces = []
        for i in range(n):
            a, b = 4*i, 4*((i+1) % n)
            for j in range(4):
                k = (j+1) % 4
                faces.append((a+j, b+j, b+k, a+k))
        m.mesh(color, vertices, faces)
    # 立柱与轮轴错开 15°，中间穿过底盘外圈。
    for i in range(12):
        t = (i+.5)*tau/12
        x, y = (radius-.011)*cos(t), (radius-.011)*sin(t)
        m.rod(color, (x, y, .064), (x, y, .316), .008, 8)


def _wheel(m, bot, angle, name, deck):
    m.group(f"R3_Wheel_{name}")
    r, arm = bot["wheel_radius"], bot["wheel_arm"]
    axis = (cos(angle), sin(angle), 0)
    center = (arm*axis[0], arm*axis[1], r)
    for color, radius, half in (("Steel", .82*r, .023), ("Gold", .36*r, .029)):
        m.rod(color, _offset(center, axis, -half), _offset(center, axis, half), radius, 24)
    m.rod("Tire", _offset(center, axis, -.12), _offset(center, axis, -.025), .036, 16)
    # 轮轴外端的轴承与内侧电机座通过两根支撑接到底板。
    m.rod("Gold", center, _offset(center, axis, .059), .017, 12)
    for offset in (-.065, .045):
        x, y, z = _offset(center, axis, offset)
        m.rod("Alloy", (x, y, z), (x, y, deck-.035), .011, 4)
    for i in range(12):
        t = i*tau/12
        p = _offset(center, (-axis[1]*sin(t), axis[0]*sin(t), cos(t)), .84*r)
        d = (-axis[1]*cos(t), axis[0]*cos(t), -sin(t))
        m.rod("Tire", _offset(p, d, -.20*r), _offset(p, d, .20*r), .16*r, 8)


def _ball(m, center, r):
    m.group("R3_Ball")
    v = [_offset(center, (0, 0, -r))]
    faces = []
    rows, n = 16, 32
    for j in range(1, rows):
        a = pi*(j/rows-.5)
        for i in range(n):
            t = tau*i/n
            v.append(_offset(center, (cos(a)*cos(t), cos(a)*sin(t), sin(a)), r))
            start = 1 + (j-1)*n
            p, q = start+i, start+(i+1)%n
            faces.append((0, q, p) if j == 1 else (p-n, q-n, q, p))
            if j == rows-1:
                faces.append((p, q, start+n))
    m.mesh("Orange", v + [_offset(center, (0, 0, r))], faces)
    for a in (0, pi/2):
        m.chain("Tire", [_offset(center, (cos(t)*cos(a), cos(t)*sin(a), sin(t)), r)
                         for t in (i*tau/48 for i in range(49))], .0025, 5)


def _robot(m, b, radius):
    g, height, reach = b["guard"], b["height"], b["envelope"]
    deck = 2*b["wheel_radius"]+.045
    m.group("R3_Chassis")
    m.rod("Teal", (0, 0, deck-.04), (0, 0, deck), g*.92, 24)
    m.chain("Steel", [((g-.016)*cos(i*pi/12), (g-.016)*sin(i*pi/12), deck-.03)
                      for i in range(25)], .016, 4)
    for i, name in enumerate(("Front", "Left", "Right")):
        _wheel(m, b, i*tau/3, name, deck)
    m.group("R3_Frame")
    for y in (-g*.49, g*.49):
        m.chain("Alloy", [(x, y, z) for x, z in
                          ((-g*.64, deck), (-g*.4, height-.02), (g*.52, height-.02), (g*.68, deck))], .015, 4)
        m.rod("Alloy", (-g*.64, y, deck), (g*.52, y, height-.02), .011, 4)
    for x in (-g*.4, g*.52):
        m.box("Alloy", x, 0, height-.02, .03, g*.98, .03)
    m.group("R3_Pickup")
    for y in (-.15, .15):
        m.chain("Teal", [(0, y, height-.055), (reach-.10, y, height-.055),
                         (reach-.10, y, height-.53)], .014, 4)
        m.box("Gold", reach-.10, y, height-.53, .14, .035, .055)
    m.group("R3_Launcher")
    t, a = radians(b["pitch_deg"]), radians(b["mount_deg"])
    center = (b["release_forward"], b["release_left"], b["release_height"])
    direction = (cos(t)*cos(a), cos(t)*sin(a), sin(t))
    for y in (-radius, radius):
        end = _offset(center, (-sin(a), cos(a), 0), y)
        m.rod("Steel", _offset(end, direction, -2.35*g), end, .019, 4)
    _ball(m, center, radius)


def write_obj(folder: Path, config: dict) -> None:
    """导出展示模型和同名材质。地面向上为 Z，车头沿本地 +X。"""
    f, p = config["field"], config["pose"]
    length, width, fence = f["length"], f["width"], f["fence"]
    h, line = f["fence_height"], f["line"]
    m = _Model()
    m.group("Court")
    m.box("Maple", length/2, width/2, -.025, length, width, .05)
    for y in (-fence/2, width+fence/2):
        m.box("Steel", length/2, y, h/2, length+2*fence, fence, h)
    for x in (-fence/2, length+fence/2):
        m.box("Steel", x, width/2, h/2, fence, width, h)
    m.group("Boundary")
    m.stripe((length-line)/2, 0, line, width)
    for x, side, color in ((0, "West", "Blue"), (length, "East", "Red")):
        m.frame(x, width/2, pi if x else 0)
        _lines(m, f, side, color)
        _basket(m, f, side, color)
    m.frame(p["x"], p["y"], radians(p["yaw_deg"]))
    _guard(m, config["robot"]["guard"], "Blue" if config["attack"] == "right" else "Red")
    _robot(m, config["robot"], f["ball_diameter"]/2)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "R3-court.obj").write_text("\n".join(m.lines) + "\n", encoding="utf-8")
    materials = []
    for name, code in COLORS.items():
        rgb = " ".join(f"{n/255:.4f}" for n in bytes.fromhex(code))
        materials.append(f"newmtl {name}\nKd {rgb}\n")
    (folder / "R3-court.mtl").write_text("\n".join(materials), encoding="utf-8")
