# 编译、跑测试和看 Ozone

手上还没有板子，也能把电脑发动作、主板给电机目标、电脑收结果这段流程走一遍。下面的测试用模拟的电机、门信号和气控回报。要查实车线束或判断一球有没有进，去看[接线](hardware.md)和[试投](shooting.md)。

## VS Code 里选哪个任务

| 想做的事 | “终端 → 运行任务”里选 | 结果 |
| --- | --- | --- |
| 调试 | **R3 Build Debug ELF**，也可以按 Ctrl+Shift+B | `build/Debug/RC27-R3.elf` |
| 编译 Release | **R3 Build Release ELF** | `build/Release/RC27-R3.elf` |
| 生成工作台 | **R3 Workbench** | 打开 `build/court/index.html`，可看场地和已有回放 |
| 不接板跑一遍 | **R3 Offline Tests** | 编译 Debug，跑控制逻辑和 ARM 检查，更新仿真回放和工作台 |
| 连接 DAPLink | **R3 OpenOCD (CMSIS-DAP / SWD)** | 启动 OpenOCD，保留终端给 Ozone 用 |

找不到任务，先看打开的文件夹里有没有 [.vscode/tasks.json](../.vscode/tasks.json)。编译用 CMake、Ninja 和 Arm GNU。跑测试还要 Python 3.10 以上，以及能给电脑本机编译 C++23 的 g++。如果找不到它，把 `CXX` 指到本机的 g++。交叉编译器 `arm-none-eabi-g++` 生成的程序没法直接在电脑上跑。

在仓库根目录也能直接敲命令。只调 Debug 可以跳过最后两行。

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel 8
cmake -P tools/check.cmake
cmake -DCHECK_ONLY=ON -P tools/openocd.cmake
cmake --preset Release
cmake --build --preset Release --parallel 8
```

带 `CHECK_ONLY` 的命令只查 OpenOCD 配置，不初始化探针。找不到程序就查 PATH 或 `OPENOCD_ROOT/bin`，[脚本](../tools/openocd.cmake)里也留了本机 xPack 的路径。3333 已被占用时，先看是不是前一个 OpenOCD 还在跑。相关说明见 [VS Code 任务](https://code.visualstudio.com/docs/debugtest/tasks)和 [OpenOCD 的 GDB 接口](https://openocd.org/doc/html/GDB-and-OpenOCD.html)。

## 测试失败，先看哪一段

[tools/check.cmake](../tools/check.cmake) 依次运行两个脚本。想单独重跑，在根目录用 `python tests/check.py` 或 `python tests/check_arm.py`。

- [check.py](../tests/check.py) 在电脑上编译车上的控制代码，跑 C++ 检查和 Python 测试。包括[发射过门和停稳](../tests/launcher_tests.cpp)、[三路 CAN 发晚了怎么办](../tests/actuator_tests.cpp)、[UDP 本机回环和气控 CRC](../tests/test_host.py)。其中[模拟器](../tests/simulator.cpp)直接交换 52 字节和 100 字节的包，不往车上发。
- [check_arm.py](../tests/check_arm.py) 需要先编好 Debug。它查 ELF 的向量表、符号、调试信息和内存段，还在临时副本里检查缺引脚时能否挡住编译，以及补上模拟配置后相关代码能否通过语法检查。不会生成一份带假引脚的可烧录固件。

跑完双击 `build/court/index.html`，切到“任务回放”看带导航的[仿真记录](../host/README.md)。工作台里也能直接导入 `build/tests/mission.json`。[这组测试](../tests/test_upper.py)用模拟的 ROS 消息和时钟调用实际的桥接代码，对端运行 C++ 主控逻辑。它不启动 ROS 2 中间件，不连实车。里程计和输入超时另见[三轮测试](../tests/test_odometry.py)和[控制测试](../tests/test_control.py)。

只看原地双拍、装球、投篮的回执，查 `build/tests/mission_trace.txt`。模拟器里的传动和速度跟随是理想值。下面是一次测试的末尾。

```text
2950 ms  SHOOT     OUTWARD      RUNNING   #3 bounces=2 air=000 gates=(0,0) NONE
3150 ms  SHOOT     BRAKE        RUNNING   #3 bounces=2 air=000 gates=(1,0) NONE
3180 ms  SHOOT     RETURN       RUNNING   #3 bounces=2 air=000 gates=(1,0) NONE
4430 ms  SHOOT     STOPPING     RUNNING   #3 bounces=2 air=000 gates=(1,1) NONE
4460 ms  SHOOT     IDLE         DONE      #3 bounces=2 air=000 gates=(1,1) NONE
```

先看 `#3`，这五行是同一次投篮。`gates` 从 `(0,0)` 变成 `(1,0)`，说明去程门触发了。回程门触发后变成 `(1,1)`，还要再等两台电机停稳，才有最后的 `DONE`。Python 里写的 `BRAKE` 对应 C++ 的 `ReverseWait`。这几行的毫秒数只属于模拟器。

## Ozone 里看什么

换了目录先重新编 Debug，以免 ELF 还指向旧路径。打开 [RC27-R3.jdebug](../RC27-R3.jdebug)。接实物前先隔离动力，用 [SWD](hardware.md) 接 DAPLink，等 OpenOCD 在 `127.0.0.1:3333` 监听，再启动调试。先在 `main` 验证源码定位。带动力时请看日志和回传，别停在断点上。

| 现象 | 在 Watched Data 里展开 |
| --- | --- |
| 看不出是哪个动作没过 | `robot::telemetry.data`，先看 `action_id`、`result`、`fault`，发射前看 `ready`，动作中看 `phase` |
| 手转轮子，查接线顺序 | `robot::telemetry.data.wheel_rpm` 依次是前、左、右，`online` 的低三位对应同一顺序。三个 C620 都在线时 `(online & 0x07) == 0x07` |
| 底盘跟不上给定轮速 | `robot::actuators.m_cmd` 里对照 `out.wheels` 和 `wheel_fb_rpm`。再看 `robot::chassis_f_motor.m_speed_pid` 的目标、反馈和电流，左、右轮把 `f` 换成 `l`、`r` |
| 遥控、上位机到底谁在管 | `robot::auto_coordinator`，对照 `mode` 和 `flags` |
| 发射或拍球走到一半 | `robot::launcher.m_phase`、`robot::ball_handler`，对照两门计数、`travel_m` 和 `gate_rpm` |
| 报 `CanTx` | `robot::actuators` 的 `m_pending` 和 `m_failed` |
| 夹爪不动 | `robot::air_feedback.data`，对照回传的 `air_requested`、`air_actual` |
| 进了错误处理 | [`Asserter::source`](../MODULE/asserter/README.md)，看文件、行号和条件 |
| 找不到 CAN 任务 | `control_task`、`can1_comm_task`、`can2_comm_task`、`can3_comm_task`。默认关闭输出，CAN 任务初始化后就退出，接收中断还在 |

`m_pending` 的值里 `1 / 2 / 4` 分别代表 CAN1 / CAN2 / CAN3。每次发布新目标，它都会重新装入本轮要发的总线，`m_failed` 也会清掉。正常情况下各路发完依次清位。下一轮采样前还有位没清，或这轮提交失败、跨了周期，都会触发保护。要查偶发故障，结合[提交记录](../APP/robot/actuators.hpp)和总线时间一起看。

## 旧测试记录，方便以后对比

下面是 2026-12-28 建 Git 仓库前的结果。当时 `GIT_INFO` 是 `unknown`。现在编译会带[分支和提交号](../MODULE/build_info/README.md)，镜像大小可能差几个字节。以下数字别当成本机编译的硬性要求。

| 预设 | Flash | DTCM | D1 | D2 |
| --- | ---: | ---: | ---: | ---: |
| Debug | 266976 B | 52072 B | 81072 B | 12480 B |
| Release | 135804 B | 52056 B | 81072 B | 12480 B |

- 用 Arm GNU 15.2.1、CMake 4.4、Ninja，两种预设各编了 168 个源文件。Debug 是 ELF32、DWARF 4，向量表在 `0x08000000`，DMA 区在 `0x30000000`，任务区在 `0x24000000`。三个 CAN 任务各留了 8192 B 栈。默认两种固件都没链接电机目标发送回调。
- 换到带空格的目录重新编译，两个预设各自的 Flash 内容和原目录一致。调试路径各自保留。用 `addr2line` 能找到 `AutoCoordinator::periodic()`。
- 原生 g++ 15.2 跑过 874 次 C++ 检查，含循环里的重复检查，另有 14 个 Python 测试。控制、配置、设备编解码等代码也单独查过变量遮蔽、类型转换、符号转换和浮点提升警告。
- 当时还拿重构前的本地备份做了对比。320 个场景共 337000 个周期，走过 14 个阶段，每周期 100 字节回传和 26 字节执行器目标一致。另比过 100000 组电机与编码器数据、32000 步上位机调用、12 字节气控样帧和整套动作轨迹。这部分依赖旧备份，不在常规测试里。

### 那次 Ozone 出过哪些提示

OpenOCD xPack 0.12.0 只离线读过脚本。Ozone 3.50a 打开工程时识别了 91 个编译单元和 FreeRTOS Cortex-M 插件，基址为 `0x08000000`。用 GDB 对过 19 个地址和 1 个大小，`robot::telemetry.data` 是 100 字节。

`Elf.GetExprValue` 对 `gate_rpm` 和四个任务对象取址时返回的整数是 0，日志里的 `value bytes` 按小端读却和 GDB 一致。碰到这个情况，直接按变量名展开。离线加载还报过 `SetVectorCatch`、DWARF 位置描述和 `DW_AT_name` 提示。19 处 Thumb 反汇编警告用 `arm-none-eabi-objdump -d` 复查过，都指到 32 位 `BL` 的后半个字，从指令起点可以正常解码。

**还没上板验证的部分**包括实机断点和调用栈、网口收发、任务抢占和栈余量、总线负载、急停和断线后的实物动作。轮径、线序、极性、制动余量和投篮效果也得在车上测。
