"""生成 R3 离线场地工具、三维模型、导航底图和试投记录表。"""
import argparse
import csv
import json
import math
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from rc_mission.court import arc_stations, skills_route, validate
from rc_mission.court_map import write_map
from rc_mission.court_obj import write_obj
from rc_mission.court_view import write_viewer

ASSETS = Path(__file__).resolve().parent / "court"
DEFAULT_OUT = ASSETS.parents[1] / "build/court"
FILES = ("R3-court.html", "R3-3D.html", "R3-court.obj", "R3-court.mtl",
         "court.pgm", "court.yaml", "court-tall.pgm", "court-tall.yaml",
         "shot_points.csv", "skills_route.csv", "parameters.json")
SHOT_COLUMNS = ["方位_deg", "车心X_m", "车心Y_m", "车头_deg", "出手X_m", "出手Y_m",
                "出手距筐_m", "篮高_mm", "离线余量_m", "出手高度_m", "仰角_deg", "标定表_rpm",
                "目标_rpm", "A实测_rpm", "B实测_rpm", "球速_m_s", "长短_cm", "左右_cm", "进球", "备注"]


def write_playground(out: Path, model: str):
    page = (ASSETS / "playground.html").read_text(encoding="utf-8")
    for tag, filename in (("STYLE", "style.css"), ("GEOMETRY", "geometry.js"), ("APP", "app.js")):
        page = page.replace(f"/*{tag}*/", (ASSETS / filename).read_text(encoding="utf-8"))
    page = page.replace("SHOT_COLUMNS_JSON", json.dumps(SHOT_COLUMNS, ensure_ascii=False))
    page = page.replace("MODEL_JSON", model.replace("<", r"\u003c"))
    (out / "R3-court.html").write_text(page, encoding="utf-8")


def write_points(out: Path, cfg: dict):
    field, robot = cfg["field"], cfg["robot"]
    with (out / "shot_points.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        rows = csv.writer(stream)
        rows.writerow(SHOT_COLUMNS)
        for angle, x, y, yaw, p in arc_stations(cfg):
            row = [angle, round(x, 4), round(y, 4), round(math.degrees(yaw), 3),
                   round(p.release_x, 4), round(p.release_y, 4), round(p.distance, 4),
                   round(field["rim_height"] * 1000), round(p.arc_gap, 4),
                   robot["release_height"], robot["pitch_deg"]]
            rows.writerow(row + [""] * (len(SHOT_COLUMNS) - len(row)))
    with (out / "skills_route.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        rows = csv.writer(stream)
        rows.writerow(["点号", "X_m", "Y_m", "上一段长度_m"])
        route = skills_route(field)
        for i, (x, y) in enumerate(route):
            last = round(math.dist(route[i], route[i-1]), 4) if i else ""
            rows.writerow(["S" if i in (0, len(route)-1) else i, round(x, 4), round(y, 4), last])


def generate(cfg: dict, out: Path) -> Path:
    validate(cfg)
    model = json.dumps(cfg, indent=2, ensure_ascii=False, allow_nan=False)
    write_map(out, cfg)
    write_points(out, cfg)
    write_obj(out, cfg)
    write_viewer(out, cfg)
    write_playground(out, model)
    (out / "parameters.json").write_text(model + "\n", encoding="utf-8")
    archive = out / "R3-2025.zip"
    with ZipFile(archive, "w", compression=ZIP_DEFLATED) as package:
        for name in FILES:
            package.write(out / name, name)
        package.write(ASSETS / "README.md", "README.md")
    return archive


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=ASSETS / "model.json", help="模型参数，例如 model.local.json")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT, help="生成目录，同名输出文件会被覆盖")
    args = parser.parse_args()
    try:
        cfg = json.loads(args.model.read_text(encoding="utf-8-sig"))
        archive = generate(cfg, args.out)
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
        parser.error(f"无法生成场地，请检查配置和输出目录。{exc}")
    for name in ("R3-court.html", "R3-3D.html", archive.name):
        print((args.out / name).resolve())


if __name__ == "__main__":
    main()
