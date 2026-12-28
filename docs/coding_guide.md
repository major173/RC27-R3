# 在 R3 上改代码

比如要换一只发射光电门。换引脚就去 CubeMX，改电平和计数看 [limit_inputs.cpp](../APP/robot/limit_inputs.cpp)，调触发位置看 [robot_config.hpp](../APP/robot/robot_config.hpp)。只有“过了门以后车该怎么做”变了，才需要动 [launcher.cpp](../APP/launcher/launcher.cpp)。

## 先找对文件

| 要改的东西 | 从这里找 |
| --- | --- |
| 这台车用哪块板、哪个 ID、谁接哪条总线 | [设备对象](../APP/robot/robot.hpp)、[配置项及单位](../APP/robot/config_types.hpp) |
| 一条命令怎么变成动作 | [采样和发布](../APP/robot/robot_io.cpp)、[控制权和动作选择](../APP/auto_mission/auto_coordinator.cpp) |
| 电机转速、伸缩电流、行程 | [电机和编码器](../MODULE/motor/README.md)、[PID](../MODULE/pid/README.md)、[CAN](../BSP/can_bus/README.md) |
| 拨杆、夹爪、推杆 | [遥控器](../MODULE/remote_controller/README.md)、[气控板](../MODULE/air_ctrl/README.md)、[RS485](../BSP/rs485_bus/README.md) |
| 串口丢字节、校验不对、DMA 缓冲放哪 | [UART](../BSP/uart_port/README.md)、[组帧和拆包](../MODULE/frame_codec/README.md)、[内存分配](../BSP/memory_map/README.md) |
| 任务在哪建、数据怎么传 | [任务和队列](../MODULE/rtos_resource_wrapper/README.md)、[任务间快照](../APP/robot/exchange.hpp) |
| 看启动日志、找断言 | [版本号](../MODULE/build_info/README.md)、[定长字符串](../Algorithm/static_string/README.md)、[断言记录](../MODULE/asserter/README.md) |

`APP` 管这台车的接法和动作。`BSP` 管外设，`MODULE` 放驱动和通用模块，`Algorithm` 放通用工具。后面几层不要反过来包含 `APP` 的头文件。比如换 CAN ID 就改设备对象，别在 VESC 驱动里写死“前轮是 1 号”。

这几层用 C++23，工程没有启用 C++ Modules。第三方库保留原来的写法。改外设要用 CubeMX 打开 [RC27-TR2.ioc](../RC27-TR2.ioc)，生成后一起检查配置文件和生成代码，别手改 `.ioc`。

### 为什么工程还叫 RC27-TR2.ioc

这块板沿用了 TR2 的 CubeMX 配置名，CMake 编出来的目标叫 RC27-R3。只拉这个仓库就能编，不用把 TR2 和旧 R3 放到旁边。

移植时用的是 TR2 的 `feature/auto-mission-passthrough@e07d184`，也对照了 `origin/feature/auto-mission@022804e` 和旧 R3 的 `h7_main@6c5a6e0`。前一条分支由上位机直接给各轴和阀下目标，后一条 TR2 分支有分机构的动作。R3 保留了 TR2 的任务、驱动和 UDP 通信方式。双拍、装球和发射由上位机选动作，主板看限位和光电门决定下一步。

旧车的转向机构、场地定位、相机拟合公式、队友通信和语音没有搬过来。

<details>
<summary>最初移植时，哪些源码和 TR2 一样？</summary>

BSP 的 12 个文件、Algorithm 的 2 个文件和 TR2 一致。MODULE 的 37 个文件里 27 个未改、4 个调整过、6 个新增，主要补了气控回读、VESC 和行程编码器。Core、Drivers、Middlewares、LWIP 沿用了原板的代码。

</details>

## 名字短一点，单位写清楚

`rpm` 在这台车上通常指机械转速。看到 `travel_m`、`yaw_rad`、`gyro_rad_s`、`brake_ma`、`timeout_ms`，不用翻到赋值那一行猜单位。常用的 `cfg`、`rc`、`cmd`、`fb`、`pkt`、`buf` 分别指配置、遥控、指令、反馈、报文和缓冲区。再缩就看不懂的词写全。

| 对象 | 写法 | 例子 |
| --- | --- | --- |
| 类、结构体、枚举类型、模板参数 | 大写驼峰，缩写按一个单词写 | `CanBus`、`UserId`、`QueueSize` |
| 函数、方法、命名空间 | 小写加下划线 | `read_limits()`、`auto_mission` |
| 独立全局变量 | `g_` 开头 | `g_out_edges` |
| 类里的数据成员 | `m_` 开头，传数据的结构体可以省 | `m_phase`、`limits.gate_home` |
| 有独立名字的常量 | `k` 加大写驼峰，不给模板参数或类型特征加 | `kLimitDebounceMs` |
| 宏 | 大写加下划线 | `RUNTIME_ASSERT` |

沿用 TR2 已有的 `robot::reach_motor`、`can2_comm_task` 这类设备和任务名。新写代码用 4 个空格缩进，左花括号同行，运算符两侧、逗号后面留空格。头文件用 `#pragma once`。用到板级 HAL 定义时优先包含 `main.h`，别让编辑器补一串顺序敏感的芯片头文件。

## 写控制逻辑时

- 先处理掉线、超时、参数越界，再写正常动作。互斥的几种情况用 `if / else if / else` 或 `switch`。把“能否发射”和“开始发射”分开，判断时别顺手改状态，更别依赖求值顺序。
- 函数名能说明它做的一件事就够了。条件太长就拆成有名字的判断。三元表达式只做简单取值，不嵌套。
- 大对象一定存在就传引用，可以缺席才传指针并处理空值。取值函数加 `[[nodiscard]]`。只回状态码的操作不用一律加。只关心成败用 `bool`，可能没数据用 `std::optional`，要说清失败原因用 `std::expected`。返回局部对象直接 `return value;`。
- 编译时已知的约束用 `static_assert`、类型特征或 `concept`。像串口配置不对、启动后没法继续的情况，用 `RUNTIME_ASSERT` 留下位置，别直接进 `Error_Handler()`。运行中可能出现的掉线和拒绝动作要正常处理并回报原因，不要靠断言停车或层层重复同一检查。
- 用简体中文写注释，公开接口用 Doxygen 说明单位、调用环境和限制。值得写的是为什么回程前要重新记 G2 的计数。代码里已经写清的赋值不必再解释一遍。改逻辑时一起改注释。

## 任务和中断之间

[光电门中断](../APP/robot/limit_inputs.cpp)只记次数，换向交给 1 ms 控制任务。照这个思路先想清楚一段代码是在调度器启动前、任务里，还是中断里跑。中断里别等串口、打长日志或做耗时计算。

多个地方共用的数据要明确谁写、谁读。单个计数可以用原子变量，一组要同时更新的数用短临界区或队列。`volatile` 不能代替同步。临界区里只拷必要的数据，让 `rtos::CriticalSection` 在各个返回路径上恢复中断状态。PID、组帧和发送都放到外面。

设备向总线登记的是地址，任务返回后地址还得有效。优先用静态对象、定长数组或不分配堆内存的链表，减少可变全局量。用 `std::vector`、`std::string` 或 `std::function` 之前先确认有没有动态分配。状态和操作总一起出现、还可能有多个实例时再封装成类。尽量让成员自己管理资源，遵循零法则。不要为了看一个变量就把别人的私有成员改成公开。

结构体直接写 `struct`，不用再套 `typedef`。能用常量和函数就少写宏。实现里临时用的宏用完 `#undef`，尤其留意参数会不会求值两次。

## 提交前

看一遍改动有没有漏初始化、隐式窄化、越界、悬空引用、堆分配或数据竞争。接口改了就查调用方，处理编译警告，按[编译和测试说明](validation.md)跑受影响的用例。合并和烧录前再看一遍输出开关，删掉临时监视变量。提交怎么拆见[仓库约定](../AGENTS.md)。
