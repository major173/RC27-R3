# 六台电机和一个行程编码器

查电机先看 [robot.hpp](../../APP/robot/robot.hpp)。底盘三台 M3508 各配一个 C620，伸缩一台 M2006 配一个 C610，发射用两路 VESC。

| 车上的位置 | 程序里的名字 | 反馈 ID | 在哪儿给目标 |
| --- | --- | --- | --- |
| 前轮、左轮、右轮 | `chassis_f_motor`、`chassis_l_motor`、`chassis_r_motor` | 标准 `0x201`、`0x202`、`0x203` | [CAN1](../../APP/tasks/can1_comm_task.cpp)，按轮速误差算电流 mA |
| 伸缩 M2006 | `reach_motor` | 标准 `0x201` | [CAN2](../../APP/tasks/can2_comm_task.cpp)，速度环算出电流 mA |
| 发射 A、B | `launch_a_motor`、`launch_b_motor` | 扩展 `0x904`、`0x905` | [CAN3](../../APP/tasks/can3_comm_task.cpp)，共用一个机械转速目标 |
| 发射行程 | `travel_encoder` | 标准 `0x003` | 只收反馈，不给它发命令 |

## 三台 M3508 共用一帧电流指令

在 CAN1 上抓标准帧 `0x200`。每两个字节是一台 C620 的有符号电流指令，高字节在前。依次是前轮、左轮、右轮，最后两个字节固定为零。每台电调的反馈各走一个 ID，别把 CAN2 的 `0x201` 当成前轮。

原装减速箱直接带轮子。C620 的转速反馈是转子 rpm，[驱动](c6x0.hpp)已按 `3591/187` 换成输出轴 rad/s。[主控采样](../../APP/robot/robot_io.cpp)再按安装方向换成轮端 rpm，传给上位机。比如转子是 3591 rpm，轮子就是 187 rpm，别再除一次减速比。

[CAN1 任务](../../APP/tasks/can1_comm_task.cpp)用同一周期的目标轮速和实测轮速，分别算出三路电流。整车零速或停止时会清掉电流和积分。车还在走时，某个轮子目标为零，那个轮子的速度环仍工作。三台里有一台掉线，控制任务就撤掉整车输出。

## 发射 VESC 的转速怎么换算

CAN3 的发射电机沿用旧配置，7 极对、减速比 1。方向为正时，STATUS 回 700 eRPM，`rpm()` 读到的是 100。换电机或传动后先核实[配置](../../APP/robot/config_types.hpp)。

[`VescMotor`](vesc_motor.hpp) 的 `set_rpm(rpm, brake_ma)` 只记目标，[总线任务](../../APP/tasks/can_comm.hpp)调用 `build_tx()` 才组帧。`enable()` 允许使用目标，`disable()` 会清掉转速和制动请求。下面是[实际编解码](vesc_protocol.hpp)的规则，ID 都是扩展帧，低 8 位放电调编号。

| 抓到的 ID | 字节里装的是什么 |
| --- | --- |
| `0x900 + id` | STATUS 要开周期上报。前 4 字节是有符号大端 eRPM，接着 2 字节是有符号大端电流，乘 0.1 得 A |
| `0x300 + id` | 前 4 字节发有符号大端电转速，等于目标机械 rpm × 极对数 × 减速比 × 方向 |
| `0x200 + id` | 目标为零并明确给了有效制动电流，前 4 字节发 mA |
| `0x100 + id` | 零电流。关使能、未请求制动的零速、无效转速都会落到这里 |

驱动只编码绝对值 1～1000000 的 eRPM，制动电流编码范围 1～70000 mA。这里只讲报文能表示什么，实际限值按电调、供电和机构另定。**零电流时机构还可能继续滑。** 默认固件里整条总线的发送任务都关了，连零电流帧也不会循环发。

VESC 这里能读 `rpm()` 和 `current_a()`，STATUS 没有提供本车要的直线位置。发射走了多远要读 [`travel_encoder.sensor().travel_m`](../encoder/travel_encoder.hpp)。它把标准帧 `data[3..6]` 当作小端无符号数。两个电调都在线、行程却不动时，按[发射调试](../../docs/shooting.md)单查编码器和门信号。

## 伸缩为什么发的是电流

[`set_reach()`](../../APP/tasks/can2_comm_task.cpp) 先把收回为正的目标乘 `sign`，再把同一周期采到的实际速度和目标速度交给 [`reach_pid`](../pid/README.md)。算出的电流写给 C610。目标为零时会 `disable()` 并重置 PID。目标电流无效时也会禁用电机，避免沿用上一次的值。

[`C6x0Bus`](c6x0.hpp) 在一条 CAN 上只建一个。ID 1～4 共用标准帧 `0x200`，5～8 共用 `0x1FF`。只发登记了电机的组。组内没用的槽位填零，电机禁用后也会继续发这组零电流。CAN1 用第一组的 ID 1～3，CAN2 只用第一组的 ID 1。

| 驱动 | 普通 `C6x0Motor` 默认减速比 | 协议满量程 | 收到 8 字节反馈后 |
| --- | --- | --- | --- |
| C610 | 36 | 10000 mA 对应 10000 | `data[7]` 是错误码，`get_error_code()` 为零才算正常。温度没有更新 |
| C620 | 通用默认值 19，R3 底盘启动时改为 3591/187 | 20000 mA 对应 16384 | `data[6]` 是温度，错误码保持零。首帧记位置零点，同时更新速度、电流和温度 |

电调 ID 取 1～8，同一总线内不重复。`init(reduction_ratio, max_output_ma)` 可以覆盖默认减速比和电流上限，不会清掉已有位置和速度。R3 伸缩用的等效减速比是旧值 55.4248，换过传动就重测。

`set_output_command({.current_ma = current})` 保存限幅后的电流。传入 NaN 或无穷大时返回 `false`，原目标还在。C610 和 C620 的编码器、速度、电流按大端解，力矩根据名义系数估算，没有补偿摩擦和效率。

## 在线、使能和真的转起来

[`MotorBase`](motor_base.hpp) 里的 `is_online()` 只看最近有效反馈是否还不到 100 ms。`get_last_feedback_ms()` 是 `0xFFFFFFFF` 表示从没收到。独立行程编码器另用 40 ms。`is_enabled()` 只表示软件放行，转没转还要看实际速度。

`get_current_speed()` 用输出轴 rad/s。有位置反馈的驱动还可以看 `get_current_single_pos()`、`get_current_sum_pos()`，单位 rad。带 `raw` 的位置、速度看转子侧。`get_current_torque()` 和 `get_current_temperature()` 是否有意义取决于具体驱动。

电机在构造时登记到 [MotorManager](motor_manager.hpp)，没有注销接口。[调试任务](../../APP/tasks/debug_task.cpp)每 100 ms 左右统计一次，`MotorManager::get_count()` 查登记总数，`get_online_count()` 查在线数。编码器单独算。把对象放在调度器启动前就建好的地方。一次要读多台电机的反馈，参照 [`sample_mechanics()`](../../APP/robot/robot_io.cpp) 在短临界区里一起取。

## 驱动里还有哪些用法

### 大疆电机的单环和双环

[`C6x0MotorWithPid<false>`](c6x0_motor_with_pid.hpp) 只提供速度环。R3 底盘用它的 `m_speed_pid` 计算同一时刻采到的三路反馈。`<true>` 还可以用位置环套速度环。每个周期选一种调用。

- `calculate_speed_and_output(target_speed_rad_s, current_feedforward_ma)` 直接给速度。
- `calculate_pos_and_output(target_pos_rad, speed_feedforward_rad_s, current_feedforward_ma)` 给累计位置。位置环输出和速度前馈相加，再按位置 PID 的 `max_out` 限速。两种前馈都可省略。

两种调用共用速度环，切换时不会自动清历史。`reset_pid()` 清积分、采样和计时，不改已经存下的电流命令。需要停机用 `disable()`。未使能、掉线或目标无效时清零并重置，重置后第一次计算先记时间，输出零。

### 用 C610 或 C620 算 MIT 力矩

[`C6x0MotorWithMit`](c6x0_motor_with_mit.hpp) 在主控上算力矩，再转成电流。每周期调用 `calculate_mit_and_output()`，它只保存电流目标，使能和总线发送仍要由外面负责。

```text
力矩 = kp × (目标位置 − 当前位置) + kd × (目标速度 − 当前速度) + torque_ff_nm
电流 mA = 1000 × 力矩 / (转子力矩系数 × 当前减速比)
```

位置和速度用输出轴的 rad、rad/s，力矩用 N·m。`kp` 是刚度，`kd` 是阻尼。只设 `kd` 是阻尼，静止时不会保持某个位置。转子力矩系数按原装输出轴名义值除以原装减速比算。M3508 用 `0.30 / (3591/187)`，M2006 用 `0.18 / 36`。改减速比要在首次反馈前完成。

### RS485 的 IM6014

[Im6014Motor](im6014.hpp) 是保留下来的另一套驱动。当前 RS485-1 给气控板用，没挂这台电机。以后要用，先为它安排合适的[总线](../../BSP/rs485_bus/README.md)。

- 构造时传总线、ID 0～14 和前馈力矩上限 `max_output_nm`。非法配置不会登记，`id()` 为 `0xFF`。`init(Config)` 成功后清空旧命令和反馈，失败保留原状态。默认减速比 38/3，模式 Stop，设备一秒超时保护开启。
- `set_output_command()` 接收输出轴的 `position_rad`、`speed_rad_s`、`torque_nm`、`kp` 和 `kd`。增益非负，只对前馈力矩做 `max_output_nm` 限幅。非法命令会保留旧目标，可用 `get_output_command()` 查。`enable()` 请求 Foc，`disable()` 请求 Stop 并清空命令，亦可用 `set_mode()`。
- `build_tx()` 需要 20 字节，`on_rx()` 可分段接收。正常轮询时由总线调用。`get_mode()` 看准备发的模式，`get_feedback_mode()` 看设备回的模式。`set_timeout_protection()` 改设备端保护请求，发出后看 `is_timeout()`。再查 `get_voltage()`、`get_winding_temperature()`、`get_error_flags()` 和 `get_warning_flags()`。
