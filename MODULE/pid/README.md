# 底盘和伸缩的速度环

## 底盘三台 M3508

先看 [robot_config.hpp](../../APP/robot/robot_config.hpp) 里的 `drive`。三台电机各用一个 `C6x0MotorWithPid<false>`，共用一套参数，各算各的电流和积分。调试时看 `robot::chassis_f_motor.m_speed_pid`，左、右轮把 `f` 换成 `l`、`r`。

- `radius_m` 是轮子半径，`arm_m` 是车中心到轮心的距离。`max_wheel_rpm` 填轮端上限。`sign` 按前、左、右排列，每项只填 1 或 −1。
- `kp` 用 mA/(rad/s)，`ki` 用 mA/rad。先让 `ki` 保持零，确认轮子转向和比例响应，再根据稳态误差考虑积分。`current_limit_ma` 是每台的限流值。20000 mA 是 C620 的协议满量程，实车要按负载和供电定。
- [CAN1 任务](../../APP/tasks/can1_comm_task.cpp)把目标和反馈都换成电机输出轴方向的 rad/s，用同一次采样算电流。调试器里 PI 的 `ref()` 和 `measure()` 用 rad/s，[上位机](../../docs/protocol.md)看到的 `wheel_rpm` 用车体约定方向的 rpm。

这些参数还没有实车标定。默认 `drive_enabled=false`，三轮都能收反馈。只打开开关、没填轮径、轮心距、轮速上限、比例增益或限流，编译时会报错。

## 伸缩电机的速度环

R3 的伸缩电机是 M2006，配 C610。[CAN2 任务](../../APP/tasks/can2_comm_task.cpp)里有一行很容易把参数看反。

```cpp
const float current = pid.calculate(cmd.reach_fb_rad_s, target);
```

**第一个数是实际速度，第二个数是目标速度。** 两个数都用输出轴 rad/s，返回值是给 C610 的电流，单位 mA。程序规定收回为正，进速度环前先把目标乘上 `sign`，和反馈方向对齐。

### 伸缩用了哪些参数

[`robot::reach_pid`](../../APP/robot/robot.hpp) 的名字是 `reach_speed`。任务启动时只配了下面两项。

```cpp
robot::reach_pid.configure({.kp = cfg.kp, .max_out = cfg.current_limit_ma});
```

所以正常运行时，电流就是 `kp × (目标速度 − 实际速度)`，最后按 `current_limit_ma` 限幅。`kp` 的单位是 mA/(rad/s)。现在 `ki`、`kd` 都是 0，也没开附加选项。

**电机没动时先查这几处。**

- [实车配置](../../APP/robot/robot_config.hpp)默认没开 `reach_enabled`，`speed_rad_s`、`kp` 和 `current_limit_ma` 也都留着零。`max_out` 为零时再大的误差也算不出非零输出。
- `target` 为零时，`set_reach()` 会禁用电机并调用 `pid.reset()`。下次非零目标的第一次计算只记时间和样本，返回零。第二次才开始出力。
- 若速度反馈越走越偏，先停下来查方向和减速比。若 `output()` 已经顶在限幅上，继续加 `kp` 也不会有更大的电流命令。
- 计时用 DWT，由 [initialization_task.cpp](../../APP/tasks/initialization_task.cpp) 在调度器启动后初始化。`dt()` 的单位是秒，计算时最小取 1 微秒。

## 查状态和改参数

[`PidController`](pid_controller.hpp) 可以用空构造、名字、配置或者名字加配置来创建。对象不能复制或移动。一个控制器只交给一个任务计算，别在另一个任务同时调用 `configure()`、`reset()` 或 `init()`。

| 调用 | 会改什么 |
| --- | --- |
| `calculate(measure, ref, feedforward)` | 用本次测量和目标算输出。第三项可省略，默认零，单位和输出相同 |
| `configure(cfg)` | 逐项读入新参数，再调用 `init()` |
| `init()` | 保留配置，清历史、计时、错误类型和计数 |
| `reset()` | 清计算历史和计时，保留配置及错误记录 |
| `config()` | 取得当前配置的引用。参数是原子字段，单项用 `load()`、`store()`，不要整份复制 |

看目标和实测用 `ref()`、`measure()`，看误差用 `err()`。想分辨哪一项在起作用，看 `pout()`、`iout()`、`dout()`、`ffout()` 和最终的 `output()`。这些读数不保证来自同一时刻，跨任务读一整组要自己同步。单独写多个参数也不能保证它们在同一个周期生效。

## 要用积分、滤波或死区时再看

用 `PidController::make_improvements({...})` 组合选项，填到 `Config::improvement`。填了参数还得打开对应开关。积分和微分按秒计算，两个低通时间常数也用秒。

| 选项 | 作用 |
| --- | --- |
| `increment_of_out` | 增量式计算，沿用上一次未加前馈、未滤波、未限幅的反馈输出。关闭时用位置式 PID |
| `trapezoid_integral` | 用相邻两次误差的均值积分 |
| `changing_integration_rate` | 误差和累计积分同号时，误差绝对值从 `coef_b` 到 `coef_b + coef_a` 之间逐步减小积分增量，再大就不加。配置取 `coef_a > coef_b >= 0` |
| `integral_limit` | 用同名参数约束累计积分输出，输出饱和时抑制继续同向累积 |
| `derivative_on_measurement` | 根据测量值变化算微分，减小目标突变带来的冲击 |
| `derivative_filter`、`output_filter` | 分别配 `derivative_lpf_rc`、`output_lpf_rc`，给微分项或最终输出做低通 |
| `error_handle` | 根据上一轮输出和相对误差累计堵转计数，超过 500 次置 `MOTOR_BLOCKED`。用 `error_count()`、`error_type()` 查。它只记错误，不会替应用停车 |

`dead_band` 是误差阈值，单位和测量值相同。阈值为正且选了策略，误差绝对值不超过阈值时才生效。多个策略同时开启时按下面的顺序取第一个。

1. `deadband_hold_output` 保持上一轮输出和已有积分。
2. `deadband_zero_output` 输出清零，保留已有积分。
3. `deadband_zero_error` 把误差当零，前馈、滤波和其余计算继续。所以进死区了也可能还有输出。

## USART3 能在线调参吗

当前不能。[debug_task.cpp](../../APP/tasks/debug_task.cpp) 只把 USART3 交给了日志。改 R3 的速度环要改配置、重新编译，接着看 [Ozone 或回传](../../docs/validation.md)。

仓库保留了 TR2 的 [Viewer 服务](../viewer/viewer.hpp)。带名字的 PID 可以登记到 Viewer，但要单独接入 `viewer::Service::bind()` 和 `periodic()` 才能通信。若以后启用，复用已经创建的 `UartPortDma<128, 128, 512>`，让服务独占接收流，不要再建一个 `huart3` 对象。

Viewer 服务通常每 1 ms 运行一次，每轮最多处理 128 字节，回复优先，约每 10 ms 尝试更新四个监视通道。对象按登记顺序编号，最多 255 个，`0xFF` 无效。

五个槽依次是 `kp`、`ki`、`kd`、`dband`、`max`，后两个对应 `dead_band` 和 `max_out`。写入时会拒绝非有限数，其他范围仍由应用负责。写参数不会自动重置，单独发重置命令才调用 `reset()`。
