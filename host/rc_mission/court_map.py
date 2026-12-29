"""导出 Nav2 的两张静态底图。底盘外廓和避障余量留给导航层处理。"""
import math
from pathlib import Path


RESOLUTION = 0.025  # m/格，50 mm 围栏占两格
UNKNOWN_BORDER = 2
OCCUPIED, UNKNOWN, FREE = 0, 127, 254


def _cells(meters: float) -> int:
    count = round(meters / RESOLUTION)
    if count <= 0 or not math.isclose(count * RESOLUTION, meters, abs_tol=1e-9):
        raise ValueError("场地长宽和围栏厚度应为 25 mm 的正整数倍")
    return count


def write_map(folder: Path, config: dict) -> None:
    """以左下角围栏内沿为 (0, 0)，+x 向右，+y 向上，单位米。"""
    field = config["field"]
    nx, ny, wall = map(_cells, (field["length"], field["width"], field["fence"]))
    pad = wall + UNKNOWN_BORDER
    width, height = nx + 2 * pad, ny + 2 * pad
    origin = -pad * RESOLUTION

    # 高车选用的保守矩形覆盖端线到篮圈外沿，横向覆盖整块篮板。
    # 配置给的是圈内径，暂用一格估算圈管厚度。实际装车须复核支架和净空。
    rim_depth = field["rim_offset"] + field["rim_diameter"] / 2 + RESOLUTION
    depth = math.ceil(max(field["board_offset"], rim_depth) / RESOLUTION - 1e-9)
    side = math.floor((field["width"] - field["board_width"]) / (2 * RESOLUTION) + 1e-9)
    if not 0 < 2 * depth < nx or not 0 <= 2 * side < ny:
        raise ValueError("篮架尺寸与场地不符")

    folder.mkdir(parents=True, exist_ok=True)
    for name, inset in (("court", 0), ("court-tall", depth)):
        image = bytearray([UNKNOWN]) * (width * height)
        for y in range(-wall, ny + wall):
            # PGM 首行在图像最上方。先铺围栏，再填可通行地面，白线不占格。
            row = (height - 1 - (y + pad)) * width + pad
            image[row - wall:row + nx + wall] = bytes([OCCUPIED]) * (nx + 2 * wall)
            if 0 <= y < ny:
                cut = inset if side <= y < ny - side else 0
                image[row + cut:row + nx - cut] = bytes([FREE]) * (nx - 2 * cut)

        header = f"P5\n{width} {height}\n255\n".encode("ascii")
        (folder / f"{name}.pgm").write_bytes(header + image)
        (folder / f"{name}.yaml").write_text(
            f"image: {name}.pgm\nmode: trinary\nresolution: {RESOLUTION}\n"
            f"origin: [{origin:g}, {origin:g}, 0]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
            encoding="ascii",
        )
