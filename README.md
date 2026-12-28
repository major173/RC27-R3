# RC27-R3 篮球车

目标板为 TR2 同款 **STM32H723ZGT6**。使用 C++23、FreeRTOS、STM32 HAL、LwIP、CMake、Ninja、Arm GNU。可以在 VS Code 编译，在 Ozone 通过 CMSIS-DAP 和 OpenOCD 调试。无需 Keil 工程。

**交付配置为观测模式。** 第一次打开时四组动力输出全部关闭，不发电机控制帧，不主动轮询气控节点。CAN 接收、遥控、IMU、UDP 遥测和调试符号可用于核对配置。未接线的限位不会被默认成已到位。接手先看[硬件分配和验收](docs/hardware.md)，所有待测参数集中在 [robot_config.hpp](APP/robot/robot_config.hpp)。

## 1. 编译和调试

1. 用 VS Code 打开仓库根目录，确认能看到 `CMakePresets.json` 和 `.vscode/tasks.json`。按 `Ctrl+Shift+B` 运行 **R3 Build Debug ELF**。默认任务先按 Debug 预设配置，再编译，文件为 `build/Debug/RC27-R3.elf`。Release 任务另列在“运行任务”里，调试请用 Debug。
2. 接实物前先隔离动力。只查看代码和符号时，在 Ozone 用 **File → Open** 打开根目录 [RC27-R3.jdebug](RC27-R3.jdebug)。它按项目相对路径打开刚才的 ELF，带 Cortex-M7F 和 FreeRTOS 插件配置。已有正确的 Ozone 会话时也可以直接打开 `RC27-R3.elf`。
3. 实机调试时，接好 DAPLink 和 SWD。在 VS Code 运行 **R3 OpenOCD (CMSIS-DAP / SWD)**，保留该终端。确认目标识别成功、GDB 服务在 `127.0.0.1:3333` 监听后，再在 Ozone 启动调试。OpenOCD 任务独立运行，默认编译不会连接、下载或烧录。
4. 先在 `main` 验证复位向量与源码定位，再看 `robot::telemetry.data`、`robot::auto_coordinator`、`robot::air_feedback.data` 和 `Asserter::source`。可按[观察项清单](docs/validation.md#ozone-观察项)展开。断点会冻结任务，带动力运行请用遥测与日志观察。

工具链需让 `cmake`、`ninja`、`arm-none-eabi-g++` 在 VS Code 的 PATH 中。OpenOCD 优先采用可用程序或 `OPENOCD_ROOT/bin`，并兼容本机 D 盘的 xPack 安装。脚本见 [tools/openocd.cmake](tools/openocd.cmake)。遇到端口冲突时检查是否已经有一个 OpenOCD 在运行。

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel 8
cmake --preset Release
cmake --build --preset Release --parallel 8
cmake -DCHECK_ONLY=ON -P tools/openocd.cmake
```

最后一行只解析调试器配置，不初始化探针。VS Code 任务机制可查[官方说明](https://code.visualstudio.com/docs/debugtest/tasks)，Ozone 连接 GDB Server 见本机 UM08025 第 5.22 节和 [OpenOCD GDB 接口](https://openocd.org/doc/html/GDB-and-OpenOCD.html)。

## 2. 从 TR2 接手 R3

先读 [robot.hpp](APP/robot/robot.hpp) 找对象，再到 [control_task.cpp](APP/tasks/control_task.cpp) 看一轮控制。这里的 `in` 是当前采样，`out` 是准许下发的目标。去程和回程属于同一条发射命令。

| 从 TR2 熟悉的入口出发 | 在 R3 看哪里 | 解决什么问题 |
| --- | --- | --- |
| `namespace robot` | [实车配置](APP/robot/robot_config.hpp) · [参数定义](APP/robot/config_types.hpp) · [对象绑定](APP/robot/robot.hpp) | 硬件归属、设备 ID、正方向、单位、哪些参数还没测 |
| `rtos::Task` | [启动注册](Core/Src/freertos.c) · [1 ms 主循环](APP/tasks/control_task.cpp) · [采样与发布](APP/robot/robot_io.cpp) | 谁读遥控、IMU、编码器和[限位](APP/robot/limit_inputs.cpp)，谁产生本周期目标 |
| `auto_mission::AutoCoordinator` | [仲裁与分发](APP/auto_mission/auto_coordinator.cpp) · [遥测](APP/auto_mission/telemetry.cpp) | 谁持有控制权，动作为什么被拒绝、完成或中止 |
| 机构的 `periodic()` | [三轮底盘](APP/chassis/omni_chassis.hpp) · [拍球装球](APP/ball_handler/ball_handler.cpp) · [准入](APP/launcher/launch_readiness.cpp) · [往返](APP/launcher/launcher.cpp) | 触发条件、传感器反馈、每阶段的目标与退出条件 |
| `can*_comm_task` | [CAN1 底盘](APP/tasks/can1_comm_task.cpp) · [CAN2 伸缩](APP/tasks/can2_comm_task.cpp) · [CAN3 发射](APP/tasks/can3_comm_task.cpp) | 谁设置转速、电流、制动，谁负责发送 |
| `rs485_comm_task` | [RS485 任务](APP/tasks/rs485_comm_task.cpp) · [气控板](MODULE/air_ctrl/README.md) | 泵阀位号、发送条件、失联保护与回读 |
| `host_comm_task` | [UDP 任务](APP/tasks/host_comm_task.cpp) · [协议](docs/protocol.md) · [主机流程](host/mission.py) | 识别心跳与动作号，跟踪两拍、装球和投篮的回执 |

**追一次发射**。在 [mission.py](host/mission.py) 找 `Action.SHOOT`，再顺着 `select_command → dispatch → Launcher::start → Launcher::periodic` 往下读。未发射先看 `ready` 缺哪一位。已发射后看 `phase`、`fault`、两门计数、`travel_m` 和 `gate_rpm`。可对照[发射测试](tests/launcher_tests.cpp)与[台架步骤](docs/shooting.md)。

**核对时序**。R3 把底盘、拍球与发射的决策放在同一个 1 ms 控制周期，避免互斥动作争用。控制任务优先发布目标，三路 CAN 任务按[公共循环](APP/tasks/can_comm.hpp)各自提交。[周期记录](APP/robot/actuators.hpp)按序号核对结果，旧回报不计入新周期。某条已启用总线漏发、跨周期或提交失败时，气路请求归零，下一次运行仲裁报 `CanTx`。总线提交成功只代表控制器接收了报文。实际动作仍需看设备反馈。

**读变量**。`cfg` 为配置，`rc` 为遥控，`pkt` 为报文，`buf` 为缓冲区，`cmd` 为指令，`fb` 为反馈。`k` 开头表示常量，`m_` 开头表示类成员。`_ms`、`_rad_s`、`_rpm`、`_ma` 分别标记毫秒、弧度每秒、机械转速和毫安。共享设备沿用 TR2 的 `robot::` 命名。

## 3. 遥控器

先确认 CRSF 通道与接收机失控保护。通道沿用 TR2，**SD 在本车定义为持续按住的许可**。上电时先松 SD，摇杆回中，SA 释放。切模式前先松 SD。SA 触发、SD 松开、遥控失联均撤销控制。

| 操作 | 结果 |
| --- | --- |
| SE 低 | 手动。右杆前后控制前后，左右控制平移，左杆水平控制旋转 |
| SE 高 | 自动。须先有主机全停握手和零速 RUN 帧。行驶时拨杆接管，回中不会自动恢复。机构运动中拨杆会停机锁定 |
| 手动 SB 低 | SC 低收回寻内限位，高伸出到外限位 |
| 手动 SB 中 | SC 低单拍，高双拍 |
| 手动 SB 高 | SC 高装球后伸出让位 |
| 独立 `air_checkout` | 仅手动，SC 低点检夹爪、高点检推杆，单次最多 200 ms，所有电机必须关闭 |

正常手动动作须从 SC 中位拨出，再次执行要先回中。投篮和传球只收带独立动作号的上位机指令。确认实际通道极性和开关位置后才允许接动力。

## 4. 不接板也能验证

在 VS Code 运行任务 **R3 Offline Tests**，将先编译 Debug，再运行下面两项检查。也可以在已配置好 Python 的终端中分别运行。

```powershell
python tests/check.py
python tests/check_arm.py
```

第一项需要 Python 3.10+ 和本机 C++23 编译器，`CXX` 可指定原生 g++。它回放同一套 C++ 控制逻辑，与 Python 主机双向交换实际格式的报文，另外检查本机 UDP 回环。时序日志写入 `build/tests/mission_trace.txt`。第二项在 Debug 编译后执行，核对 ELF、符号和内存段，并用只做语法检查的临时副本验证未接线保护与选配代码路径。两项都不会向车发送指令。

接板后运行 `python host/r3_link.py` 只接收状态。投篮测试另见[台架步骤](docs/shooting.md)。[交付核验](docs/validation.md)区分编译、回放、Ozone 离线加载与待完成的实机验收。

## 5. 迁移范围

基于 TR2 `feature/auto-mission-passthrough@e07d184`，参考 `origin/feature/auto-mission@022804e` 和旧 R3 `h7_main@6c5a6e0`。不依赖这两个目录参与构建。[RC27-TR2.ioc](RC27-TR2.ioc)保留共同板卡的原始 CubeMX 配置名，应用构建目标为 RC27-R3。修改复用信号要用 CubeMX 生成并复核差异。

按本次工程的 C/C++ 源文件、头文件及汇编文件核对，`BSP` 的 12 个文件、`Algorithm` 的 2 个文件均与 TR2 一致。`MODULE` 的 37 个文件中有 27 个相同，4 个按 R3 修改，6 个为气路回读、VESC 和行程编码器新增。`Core`、`Drivers`、`Middlewares`、`LWIP` 的对应源码沿用原板卡版本。

R3 保留行走、两次拍球、装球、避让、双电机往返投篮与传球。使用 5 ms 网络任务、1 ms 机构控制和 1 ms 气路轮询。上位机发车速与动作号，板端按传感器事件推进机构。旧舵向电机、旧场地定位、旧相机拟合式、队友通信和语音没有直接移植。相机或定位的真实数据源、各篮高命中标定和最终气路仍需由实物确定。
