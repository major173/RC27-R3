"""Build and run the production control logic on the host. No device or network is needed."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build" / "tests"


def compile_host():
    compiler = os.environ.get("CXX") or shutil.which("g++")
    if not compiler:
        compilers = sorted(Path("D:/STM32_Tool_Chain/Clion").glob("*/bin/mingw/bin/g++.exe"))
        if not compilers:
            raise SystemExit("Set CXX to a native C++23 compiler.")
        compiler = str(compilers[-1])
    BUILD.mkdir(parents=True, exist_ok=True)
    exe = BUILD / ("control_tests.exe" if os.name == "nt" else "control_tests")
    includes = [p for base in ("APP", "MODULE", "Algorithm") for p in (ROOT / base).iterdir() if p.is_dir()]
    sources = [*ROOT.glob("tests/*.cpp"), *ROOT.glob("APP/auto_mission/*.cpp"),
               *ROOT.glob("APP/launcher/*.cpp"), *ROOT.glob("APP/ball_handler/*.cpp")]
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env["PATH"]
    command = [compiler, "-std=c++23", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
               *("-I" + str(p) for p in includes), *map(str, sources), "-o", str(exe)]
    subprocess.run(command, check=True, cwd=ROOT, env=env)
    subprocess.run([exe], check=True, cwd=BUILD, env=env)
    os.environ['PATH'] = env['PATH']
    os.environ['R3_TEST_BINARY'] = str(exe)


if __name__ == "__main__":
    compile_host()
    sys.path.insert(0, str(ROOT / "host"))
    suite = unittest.defaultTestLoader.discover(str(ROOT / "tests"))
    if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
        raise SystemExit(1)
    # 仿真只更新回放和工作台，保留已经填写的试投表及其他导出文件。
    from field import DEFAULT_OUT, load_model, write_workbench
    write_workbench(load_model(), DEFAULT_OUT)
