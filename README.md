# RC27-R3 篮球车

这份程序是给 2025 年 ROBOCON 篮球车 R3 改的，按 TR2 同款主板（STM32H723ZGT6）和三个固定全向轮来写。改完后全车留六台电机，底盘用三台 M3508 配 C620，原装减速箱直连轮子。伸缩用一台 M2006 配 C610，另外两台发射电机各接一路 VESC。夹爪和推杆通过 RS485 气控板控制。

**刚刷完程序，遥控有数据，轮子却不转，这是正常的。** 串口启动日志里的 `outputs=0x00` 表示底盘、伸缩、气路和发射都关着。现在可以看遥控、IMU、CAN 反馈和上位机回传，程序不会给电机发控制帧，也不会主动问气控板要数据。

实车还差几件事。两个光电门、两个限位没定引脚，泵和阀没定通道，轮子半径、轮心距和发射行程都要实测。底盘[速度环和限流](MODULE/pid/README.md)也要上车调。**这版还没上车试投。** 改参数先看 [robot_config.hpp](APP/robot/robot_config.hpp)，别照着旧车的脚号插线。

## 打开 R3 工作台

在 VS Code 里运行 **R3 Workbench**，浏览器会自动打开工作台。下次直接双击 **`build/court/index.html`** 就行。要一起导出三维模型、导航地图和试投表，在仓库根目录运行 `python host/field.py`。

- 在“投篮选点”里摆好车、选好篮高，切到“三维场景”就能从侧面看车头和篮筐。车体尺寸暂用示例，实测后按[场地和试投说明](host/court/README.md)替换。
- 在“导航测距”里点出一条路线，看哪一段可能碰到障碍。“技能运球”里有七段比赛路线。
- 在“任务回放”里点“导航”看三轮转速，点“投篮”看八项发射条件。如果还没有回放，运行 **R3 Offline Tests**，刷新工作台就能看电脑模拟的整轮动作。

离线文件不会连接主板。接车后运行 `python host/upper.py monitor`，打开[本机工作台](http://127.0.0.1:8765/)，在“实车监视”里看回传。监视模式只收不发。要接 ROS 2、导航速度、操作员按键和篮筐观测，看[上位机说明](host/README.md)。上位机已有三轮短程里程计，场地定位、路径规划和识筐需要外部节点提供。

## 编译和调试

用 VS Code 打开这一层目录，确保终端能找到 `cmake`、`ninja` 和 `arm-none-eabi-g++`。按 `Ctrl+Shift+B` 运行 **R3 Build Debug ELF**，编译好的文件在 `build/Debug/RC27-R3.elf`。这一步不用接板子，也不会烧录。

在 Ozone 里用 **File → Open** 打开 [RC27-R3.jdebug](RC27-R3.jdebug)。它会按相对路径找到上面的 ELF，并加载 FreeRTOS 配置。

接板前先隔离电机和气路动力。用 DAPLink 接 SWD，在 VS Code 里运行 **R3 OpenOCD (CMSIS-DAP / SWD)**。等 `127.0.0.1:3333` 开始监听，留着这个终端，再到 Ozone 启动调试。

带动力时看回传和日志，打断点会把控制任务一起停住。

## 接手时常翻的几页

| 手头的事 | 去哪儿看 |
| --- | --- |
| 清点电机、分 CAN、接光电门 | [硬件和接线](docs/hardware.md) |
| 对遥控器的拨杆和通道 | [遥控器](MODULE/remote_controller/README.md) |
| 查气控板上哪个口带哪个阀 | [气泵和电磁阀](MODULE/air_ctrl/README.md) |
| 接上位机，查发出去的动作有没有做完 | [UDP 协议和收发顺序](docs/protocol.md) |
| 发射没反应、回程不停、投篮总偏短 | [发射机构怎么调](docs/shooting.md) |
| 跑测试、找 Ozone 变量、查编译报错 | [编译和排查](docs/validation.md) |
| 改程序、找驱动的用法 | [代码约定和各模块说明](docs/coding_guide.md) |

## 第一次读代码

先打开 [control_task.cpp](APP/tasks/control_task.cpp)。每隔 1 ms，控制任务跑一次这三行。

```cpp
const auto in = robot::sample();
const auto out = robot::auto_coordinator.periodic(in);
robot::publish(in, out);
```

1. [`sample()`](APP/robot/robot_io.cpp) 读这一刻的遥控、上位机指令和传感器。想知道某个数从哪来，先在 [robot.hpp](APP/robot/robot.hpp) 里找对应的设备。
2. [`AutoCoordinator`](APP/auto_mission/auto_coordinator.cpp) 决定听谁的、能不能动，再交给[底盘](APP/chassis/omni_chassis.hpp)、[拍球和装球机构](APP/ball_handler/ball_handler.cpp)或[发射机构](APP/launcher/launcher.cpp)。
3. `publish()` 把目标交给[三路 CAN 任务](APP/tasks/can_comm.hpp)和[气控任务](APP/tasks/rs485_comm_task.cpp)。[上位机通信任务](APP/tasks/host_comm_task.cpp)每 5 ms 发一次状态。

比如电脑发了 `SHOOT`，车没动。先看 `robot::telemetry.data` 里的 `action_id` 和 `result`，确认车收到的是这一球。若 `result` 是 `Rejected`，`fault` 是 `NotReady`，再对照[发射条件](docs/shooting.md)查 `ready` 缺了哪一位。
