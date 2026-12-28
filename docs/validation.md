# 交付核验

本页记录 2026-12-28 的默认观测固件。修改代码、编译器或输出配置后请重新验证。常规离线检查用 VS Code 任务 **R3 Offline Tests**，或先编译 Debug，再执行 `cmake -P tools/check.cmake`。

本页所用源码在初始化 Git 之前编译，启动日志中的 `GIT_INFO` 为 `unknown`。从仓库编译时，固件会记录分支和 7 位提交号。比较镜像前应先确认两边的 Git 版本及工作区状态相同。

## 构建与离线调试

| 范围 | 核验方法与结果 |
| --- | --- |
| VS Code | 按 [.vscode/tasks.json](../.vscode/tasks.json) 的依赖顺序调用配置和构建命令。Debug 与 Release 均独立链接，使用 Arm GNU 15.2.1、CMake 4.4 和 Ninja |
| 构建配置 | 两个预设各编译 168 个源文件。整理 CMake 前后，文件、顺序、包含路径和宏定义相同。新增 `-fmacro-prefix-map` 只缩短固件中的文件路径。使用 `addr2line` 可以从 Debug 镜像定位到 `AutoCoordinator::periodic()` 的源码 |
| 独立目录 | 将交付包解压到带空格的路径，重新配置、编译并运行完整离线测试。两种预设的 Flash 镜像与原目录对应版本逐字节相同，编译命令不依赖 TR2、旧 R3 或原工程目录。ELF 中的调试路径按各自目录保留 |
| ARM 镜像 | [check_arm.py](../tests/check_arm.py) 检查向量表、DMA、任务区、调试信息和符号。Debug 为 ARM ELF32，向量表 0x08000000，DMA 0x30000000，D1 任务区 0x24000000 |
| 输出隔离 | 默认 Debug 和 Release 均未链接设置三轮、伸缩和双发射目标的发送回调。CAN 接收保留。缺少限位引脚时，启用动力的测试配置按预期无法通过编译 |
| 选配路径 | 在临时副本中用 [sim_config.hpp](../tests/sim_config.hpp) 和测试宏执行 `-fsyntax-only`，覆盖 EXTI、机械采样、控制任务、三路 CAN 和 RS485。不会生成带模拟引脚的固件 |
| OpenOCD | xPack 0.12.0 以 noinit、shutdown 参数离线检查 CMSIS-DAP、SWD 与 STM32H7 脚本，未连接探针 |
| Ozone 3.50a | 实际离线打开 [RC27-R3.jdebug](../RC27-R3.jdebug)。识别 91 个编译单元，加载 FreeRTOS Cortex-M 插件，读取基址 0x08000000 |

| 配置 | Flash | DTCM | D1 | D2 |
| --- | ---: | ---: | ---: | ---: |
| Debug | 266976 B | 52072 B | 81072 B | 12480 B |
| Release | 135804 B | 52056 B | 81072 B | 12480 B |

表中是链接器报告的占用。D1 包含静态任务栈，新增三条 CAN 任务各预留 8192 B。Debug ELF 带 DWARF 4。当前工作区的链接日志位于 `build/Debug-verified.log` 与 `build/Release-verified.log`。

### Ozone 观察项

用 `Elf.GetExprValue` 离线求地址和大小，再用 `arm-none-eabi-gdb` 读取同一 ELF。19 个地址和 1 个大小全部一致。`robot::telemetry.data` 为 100 字节。换目录后请先重新编译 Debug，确保源码路径指向当前副本。

| 在 Watched Data 中展开 | 重点观察 |
| --- | --- |
| `robot::telemetry.data` | `ready`、`phase`、`fault`、`gate_rpm`，先查未满足的条件，再查当前阶段 |
| `robot::auto_coordinator`、`robot::launcher`、`robot::ball_handler` | 仲裁和机构状态。`robot::launcher.m_phase` 是发射机构自身的阶段 |
| `robot::actuators`、`robot::air_feedback.data` | `m_pending` 是还未回报的总线掩码，`m_failed` 记录本周期提交失败或超时。气路实际状态另看回读 |
| `can1_comm_task`、`can2_comm_task`、`can3_comm_task`、`control_task`、`Asserter::source` | 任务对象和断言位置。观测模式下 CAN 任务完成初始化后退出 |

Ozone 3.50a 对 `gate_rpm` 数组和四个任务对象的取址表达式返回整数 0，日志中的 `value bytes` 按小端解码后与 GDB 地址一致。调试时用变量名直接展开，避免手填绝对地址。

离线加载另有未连接目标时的 `SetVectorCatch` 提示、DWARF 位置描述及 `DW_AT_name` 警告和 19 处 Thumb 反汇编警告。用 `arm-none-eabi-objdump -d` 复核，19 处都位于 32 位 `BL` 指令的后半字，从指令起点可正常解码。以上核验仅涉及文件，实机断点、调用栈和变量实时值仍待检查。

## 控制与协议回放

- [常规测试](../tests/check.py)以原生 g++ 15.2 编译生产控制逻辑，执行 874 次 C++ 断言检查和 14 个 Python 测试。断言计数含循环重复检查。
- 对仲裁、拍球、发射、配置、执行器交接和设备编解码额外启用 `-Wshadow`、`-Wconversion`、`-Wsign-conversion` 和 `-Wdouble-promotion`，本机 g++ 检查通过。
- [发射测试](../tests/launcher_tests.cpp)包含独立观测、原位校验、双电机转向、短门脉冲、计数回绕、两台电机的制动后反馈、超时和中止。
- [任务交接测试](../tests/actuator_tests.cpp)覆盖乱序完成、漏发、重复、跨周期回报、单独发射与气路点检。只有启用的总线全部在当周期提交成功后，才允许气路请求通过。
- [双向回放](../tests/simulator.cpp)让 Python 主机用真实 52 字节命令和 100 字节遥测驱动 C++ 控制器，经过三路 CAN 目标交接，完成两拍、装球、让位、发射和回程。另有本机 UDP 回环和气控 CRC 校验。阶段轨迹见 `build/tests/mission_trace.txt`。

### 本轮与重构前版本的对照

下列对照使用重构前的本地备份和同一批合成输入，独立于常规测试。

| 对比范围 | 结果 |
| --- | --- |
| 下位机 | 320 组场景，337000 个控制周期，覆盖全部 14 个阶段。每周期的 100 字节遥测和 26 字节执行器目标逐字节一致 |
| 电机与编码器 | 100000 组 VESC 和行程编码器样本的发送字节、转速、电流、原始计数、行程和在线判定一致 |
| 上位机 | 32000 步整车和台架调用的命令、阶段、终止原因一致 |
| 协议与动作 | 52 字节下行、100 字节上行、12 字节气控样帧和两运一投轨迹均与原版逐字节一致 |

对照检验了同样输入下的控制决策。三路 CAN 改为独立任务后，增加了发送截止时间校验。合成回放不包含真实 FreeRTOS 抢占和总线延迟。上板先在动力隔离下观察 `robot::actuators` 的 `m_pending` 和 `m_failed`，再核对各路发送时刻、设备反馈和气控回读。

## 尚未验证

- 未烧录或接触机器人，尚未确认 SWD 实机调试、以太网链路、实际执行周期、栈余量和 CAN 总线负载。
- 没有新板插座针序、传感器输出极性、实际轮径与轮距、发射电机铭牌及气路图。最终 GPIO 必须经 CubeMX 绑定后重新生成。
- 未给电机或泵阀上电。电调反馈、功率级、物理急停、行程极限、制动余量、气控断线动作均待逐项验收。
- 尚无新的相机、定位和命中数据，无法证明真球触地次数或命中率。测试中的数值不得用作实车参数。
