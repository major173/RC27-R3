"""生成 R3 工作台和随附的三维模型、导航底图与试投记录表。"""
import argparse
import csv
import json
import math
from pathlib import Path
import webbrowser
from zipfile import ZIP_DEFLATED, ZipFile

from rc_mission.court import arc_stations, skills_route, validate
from rc_mission.court_map import write_map
from rc_mission.court_obj import write_obj
from rc_mission.workbench import ASSETS, BUILD, SHOT_COLUMNS, load_model, load_recording, page

DEFAULT_OUT = BUILD / "court"
FILES = ("index.html", "R3-court.obj", "R3-court.mtl",
         "court.pgm", "court.yaml", "court-tall.pgm", "court-tall.yaml",
         "shot_points.csv", "skills_route.csv", "parameters.json")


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


def write_workbench(cfg: dict, out: Path, frames: list | None = None, *, reuse_obj=False) -> Path:
    html = page(cfg, frames if frames is not None else load_recording(), folder=out if reuse_obj else None)
    out.mkdir(parents=True, exist_ok=True)
    entry = out / "index.html"
    entry.write_text(html, encoding="utf-8")
    return entry


def generate(cfg: dict, out: Path, frames: list | None = None) -> Path:
    validate(cfg)
    model = json.dumps(cfg, indent=2, ensure_ascii=False, allow_nan=False)
    write_map(out, cfg)
    write_points(out, cfg)
    write_obj(out, cfg)
    write_workbench(cfg, out, frames, reuse_obj=True)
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
    parser.add_argument("--open", action="store_true", help="只更新工作台并打开浏览器，不覆盖试投表和模型文件")
    args = parser.parse_args()
    try:
        cfg = load_model(args.model)
        if args.open:
            entry = write_workbench(cfg, args.out).resolve()
            print(entry)
            if not webbrowser.open(entry.as_uri()):
                print("请用浏览器打开上面的文件。")
            return
        archive = generate(cfg, args.out)
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
        parser.error(f"无法生成工作台，请检查配置和输出目录。{exc}")
    for name in ("index.html", archive.name):
        print((args.out / name).resolve())


if __name__ == "__main__":
    main()
