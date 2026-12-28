"""Verify the real Debug image and syntax-check the opt-in I/O paths. No flashing or I/O."""
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build" / "Debug"
ELF = BUILD / "RC27-R3.elf"


def inspect_image():
    def read(tool, *args):
        return subprocess.check_output(["arm-none-eabi-" + tool, *args, ELF], text=True, errors="replace")

    headers = read("objdump", "-h")
    for name, address in [(".isr_vector", "08000000"), (".dma_buffer_bss", "30000000"),
                          (".ram_d1_bss", "24000000")]:
        if not re.search(re.escape(name) + r"\s+\w+\s+" + address, headers):
            raise ValueError(name + " not at " + address)
    if ".debug_info" not in headers:
        raise ValueError("Missing debug information")
    symbols = read("nm", "-C")
    for name in ["main", "Reset_Handler", "robot::telemetry", "robot::auto_coordinator",
                 "robot::chassis", "robot::ball_handler", "robot::launcher", "robot::actuators",
                 "robot::can1_c6x0", "robot::chassis_f_motor", "robot::chassis_l_motor",
                 "robot::chassis_r_motor", "can1_comm_task", "can2_comm_task", "can3_comm_task",
                 "control_task",
                 "auto_mission::AutoCoordinator::periodic(", "r3::Launcher::periodic(",
                 "r3::BallHandler::periodic(", "pxCurrentTCB", "Asserter::source"]:
        if name not in symbols:
            raise ValueError("Missing symbol " + name)
    print("ARM image OK: vector, DMA, RTOS RAM, DWARF, control and FreeRTOS symbols")


def compiler_args(command):
    # Ninja 在 Windows 上生成 -I"含空格路径"。保留反斜杠，合并带引号的路径。
    lexer = shlex.shlex(command, posix=True)
    lexer.whitespace_split = True
    lexer.commenters = ""
    if os.name == "nt":
        lexer.escape = ""
        lexer.quotes = '"'
    args = list(lexer)
    return [arg for arg in args[:args.index("-o")] if arg != "-fstack-usage"]


def syntax_check():
    db = json.loads((BUILD / "compile_commands.json").read_text(encoding="utf-8"))
    entry = next(e for e in db if e["file"].endswith("/APP/tasks/control_task.cpp"))
    args = compiler_args(entry["command"])
    args += ["-fsyntax-only", "-Werror=return-type"]
    # 临时副本仅用于编译检查，未分配实物引脚，禁止输出目标文件。
    with tempfile.TemporaryDirectory(dir=BUILD) as tmp:
        app = Path(tmp) / "APP"
        shutil.copytree(ROOT / "APP", app)
        args = [arg.replace((ROOT / "APP").as_posix(), app.as_posix()) for arg in args]
        # 仅覆盖临时副本的配置入口。测试与 PC 回放共用同一套类型和合成参数。
        args += ["-I", str(ROOT / "tests")]
        (app / "robot/robot_config.hpp").write_text(
            '#pragma once\n#include "sim_config.hpp"\n'
            'namespace r3 { inline constexpr Config kRobot = test::kSim; }\n',
            encoding="utf-8",
        )
        limits = app / "robot/limit_inputs.cpp"
        # 即使以后板子已经生成了真实引脚标签，这个反例也必须能独立验证。
        shim = Path(tmp) / "synthetic_limits.hpp"
        lines = ['#include "main.h"']
        for name in ["INNER", "OUTER", "GATE_OUT", "GATE_HOME"]:
            lines += [f"#undef R3_{name}_Pin", f"#undef R3_{name}_GPIO_Port"]
        args += ["-include", str(shim)]
        shim.write_text("\n".join(lines) + "\n", encoding="utf-8")
        failed = subprocess.run([*args, limits], cwd=tmp, capture_output=True)
        if not failed.returncode or b"CubeMX:" not in failed.stderr:
            raise RuntimeError("Unassigned limits must block an enabled build")
        # 宏只用于检查 HAL 回调分支的 C++ 语法，不提供任何实际 GPIO 引脚。
        for i, name in enumerate(["INNER", "OUTER", "GATE_OUT", "GATE_HOME"]):
            lines += [f"#define R3_{name}_Pin {1 << i}", f"#define R3_{name}_GPIO_Port nullptr"]
        shim.write_text("\n".join(lines) + "\n", encoding="utf-8")
        tasks = app / "tasks"
        sources = [limits, app / "robot/robot_io.cpp", tasks / "control_task.cpp",
                   tasks / "can1_comm_task.cpp", tasks / "can2_comm_task.cpp",
                   tasks / "can3_comm_task.cpp", tasks / "rs485_comm_task.cpp"]
        subprocess.run([*args, *sources], check=True, cwd=tmp)
    print("ARM syntax OK: missing-input guard, EXTI, three CAN outputs and RS485 task")


if __name__ == "__main__":
    inspect_image()
    syntax_check()
