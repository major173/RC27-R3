# motor

假设我们要控制 CAN1 上的 1 号 C620 电调：每次给它一个电流目标，同时读取速度和位置。C610 和 C620 都用 `C6x0Motor`，构造时用 `C6x0Model` 区分型号。

电流单位为 mA。例如 `1000` 表示 1 A，负数表示反方向。这里直接控制电流，不会自动保持某个转速；需要稳速时，可以让 [PID](../pid/README.md) 计算电流目标，或使用 `C6x0MotorWithPid`。

```cpp
#include "c6x0.hpp"
#include "fdcan.h"

// 放在函数外，整个程序运行期间保留。
CanBus motor_bus{hfdcan1};
C6x0Bus c6x0{motor_bus};
C6x0Motor motor1{c6x0, C6x0Model::C620, 1}; // 1 是电调上设置的编号

// MX_FDCAN1_Init() 完成后、控制任务开始工作前调用一次。
bool init_motor() {
    motor1.init(19.0f, 5000.0f); // 减速比 19，电流最多 ±5000 mA
    if (!motor_bus.init()) return false;
    motor1.enable();
    return true;
}

// 在同一个控制任务中周期调用。
bool update_motor(float current_ma) {
    if (!motor1.set_output_command({.current_ma = current_ma})) return false;
    bool submitted = motor_bus.periodic(); // 把本周期目标交给 CAN 发送
    float speed = motor1.get_current_speed(); // 输出端速度，rad/s
    (void)speed; // 在这里接入自己的反馈处理
    return submitted;
}
```

先调用并检查 `init_motor()`，再在控制任务里周期调用 `update_motor(1000.0f)`。周期由应用决定，例如每 1 毫秒调用一次。总线接收配置见 [CanBus](../../BSP/can_bus/README.md)。

如果项目里已经创建了 CAN1 的总线和 `C6x0Bus`，直接使用已有对象，不要给同一个 CAN 外设再创建一套。以上是接入写法，不是给现有 `robot` 配置重复添加设备。

### C6x0Bus

管理同一条 CAN 上的 C610 和 C620，控制 1～8 号电机。每周期只发送已注册电机所在的控制组：`0x200` 对应 1～4 号，`0x1FF` 对应 5～8 号；没有注册电机的整组不组帧、不发送。组内未绑定槽位填 0。

是否发送由电机注册情况决定，已禁用电机或全部目标电流为 0 时仍发送该组零电流帧，确保停止命令持续下发。

CAN 接收中断中的 `on_rx()` 通过移位和按位或直接解析 8 字节反馈：编码器为大端 uint16，速度和电流为大端 int16，最后两字节按型号解释为温度或错误码。接收不经过 FrameCodec，电机属性仍在中断中更新；控制帧发送继续使用 FrameCodec。

- `explicit C6x0Bus(CanBus& bus)`
  - 传入电调所在的 CAN 总线，例如 `C6x0Bus c6x0{motor_bus};`。
  - 同一条总线只创建一个 `C6x0Bus`。
  - 构造时自动登记到总线，不用手动注册，也不在这里启动硬件。

平时不用调用它的组帧和接收方法。每个控制周期先更新所有电机目标，再调用一次 `motor_bus.periodic()` 即可。

### C6x0Motor

代表一台 C610 或 C620。用它设置目标、允许输出、读取反馈。

- `C6x0Motor(C6x0Bus& bus, C6x0Model model, uint8_t motor_id)`
  - `model` 填 `C6x0Model::C610` 或 `C6x0Model::C620`。
  - `motor_id` 是电调拨码，范围 1～8，同一个 `C6x0Bus` 下不能重复。
  - 创建后默认不允许输出，需要调用 `enable()`。
  - C620 默认减速比 19、电流上限 20000 mA；C610 默认减速比 36、电流上限 10000 mA。
- `void init(float reduction_ratio, float max_output_ma)`
  - 第一项是减速比，必须大于 0。
  - 第二项是电流上限，单位 mA，不能超过该型号的协议满量程。
  - 更新配置，不清空已经收到的位置和速度。
- `void enable() noexcept` / `void disable() noexcept`
  - `disable()` 把目标电流清成 0。之后仍要继续调用 `periodic()`，把零电流发给电调。
- `bool set_output_command(const OutputCommand& command) noexcept`
  - 保存目标电流，例如 `motor1.set_output_command({.current_ma = 1000.0f});`。
  - 传入 NaN、无穷大时返回 `false`，保留原来的目标。这里只保存目标，不会立即发送。
- `uint8_t get_error_code() const noexcept`
  - C610 返回第 8 字节。0 表示无异常。C620 保持 0。

电流按型号换算：

- C620：`current_ma * 16384 / 20000`。1000 mA 的协议值是 819。
- C610：`current_ma * 10000 / 10000`。1000 mA 的协议值是 1000。

C620 把第 7 字节当作温度。C610 不更新温度。两者都把电流反馈换算为输出轴名义力矩，单位 N·m；不补偿减速器效率和摩擦。C620 的第一帧反馈只记录位置零点，仍更新速度、电流和温度。

### C6x0Motor::OutputCommand

- `float current_ma{0}`
  - 目标电流，单位 mA。正负方向由电机接线和安装方向决定。

### C6x0MotorWithPid

`C6x0Motor` 的子类，自带速度环。模板参数为 `true` 时还支持位置速度双环，可以通过不同接口选择本周期的控制方式。

```cpp
inline C6x0Bus can3_c6x0{can3_bus};
inline C6x0MotorWithPid<true> m3508{can3_c6x0, C6x0Model::C620, "m3508", 1};
inline C6x0MotorWithPid<false> m2006{can3_c6x0, C6x0Model::C610, "m2006", 2};
```

```cpp
m3508.calculate_speed_and_output(1.0f); // 仅速度环，输出端目标速度为 1 rad/s
m3508.calculate_pos_and_output(2.0f);   // 位置速度双环，输出端累计位置目标为 2 rad
m2006.calculate_speed_and_output(1.0f); // <false> 仅支持速度环
```

每个控制周期选择一个接口调用。`calculate_pos_and_output(position_rad, speed_feedforward_rad_s)` 仅对 `<true>` 开放，速度前馈可省略，叠加位置环输出后受位置 PID 的 `max_out` 限制。仅速度控制不使用位置 PID 的限速值。

电机未使能、离线或目标包含非有限值时，清零电流并重置 PID。`disable()` 同样重置 PID。重置后的首次计算仅建立采样基准，输出零电流。

两个接口共用速度环，切换调用不会自动重置 PID。仅速度控制期间不更新位置 PID；需要清除积分、历史采样和计时基准时，由调用方显式调用 `reset_pid()`。该方法不修改当前电流命令；需要停机时使用 `disable()`。

### C6x0MotorWithMit

在主控执行 MIT 控制律，复用 C610/C620 的电流协议。位置和速度均是减速后输出轴的累计 rad、rad/s，力矩是 N·m：

```text
torque_nm = kp × (position_rad - 实际位置) + kd × (velocity_rad_s - 实际速度) + torque_ff_nm
current_a = torque_nm / (等效转子力矩系数 × 当前减速比)
current_ma = 1000 × current_a
```

`kp` 单位 N·m/rad，`kd` 单位 N·m·s/rad。3508 原装输出端名义系数为 0.30 N·m/A、减速比 3591/187；2006 为 0.18 N·m/A、减速比 36。等效转子系数等于原装输出端系数除以原装减速比。

```cpp
#include "c6x0_motor_with_mit.hpp"

// 复用已有的总线管理器，并替换原来同 ID 的对象。
C6x0MotorWithMit mit_motor{c6x0, C6x0Model::C620, 1};
```

构造时采用上述原装减速比、默认不使能。需要自定义减速比或电流上限时，在首次反馈前调用继承的 `init(ratio, max_current_ma)`。以下为三个独立用法，每周期选择一个执行；位置、纯阻尼、纯力矩分别为：

```cpp
mit_motor.enable(); // 应用明确允许输出。

mit_motor.calculate_mit_and_output({.position_rad = 1.0f, .kp = 0.5f, .kd = 0.05f});
// 或：纯阻尼，阻碍运动；零速时不主动保持位置。
mit_motor.calculate_mit_and_output({.kd = 0.05f});
// 或：纯力矩，原装 3508 减速比下对应约 1000 mA。
mit_motor.calculate_mit_and_output({.torque_ff_nm = 0.30f});
```

目标不变也要每周期重新计算。返回值仅表示电流目标被接受，CAN 发送仍由既有通信任务完成。调用方负责与反馈中断、发送任务同步；新类不增加在线判断、限幅、自动使能、状态机或命令缓存，保留基类已有行为。`disable()` 后仍持续发送零电流。

### Im6014Motor

控制通过 RS-485 通信的 IM6014 电机。下面以 0 号电机为例，给它输出端速度目标 `1 rad/s`，阻尼设为 `0.1`。

```cpp
#include "im6014.hpp"
#include "rs485_bus.hpp"
#include "usart.h"

// 放在函数外，rtos_resource_init() 之前创建。串口名不要与其他实例重复。
DMA_BUFFER_BSS(motor_uart) Rs485Bus::Port motor_uart{huart2, {}};
Rs485Bus rs485{motor_uart};
Im6014Motor im_motor{rs485, 0, 5.0f}; // ID 为 0，前馈力矩最多 ±5 Nm

// 串口和 RTOS 资源准备好后，在通信任务开始时调用一次。
bool init_im_motor() {
    rs485.init();
    if (motor_uart.start_receive_to_idle_dma() != HAL_OK) return false;
    if (!im_motor.set_output_command({.speed_rad_s = 1.0f, .kd = 0.1f})) return false;
    im_motor.enable();
    return true;
}

// 由同一个通信任务周期调用。
void update_im_motor() {
    rs485.periodic();
}
```

先检查 `init_im_motor()` 是否成功，再持续调用 `update_im_motor()`。运行中调用 `set_output_command()` 修改目标，总线轮询到该电机时会组帧发送，并在收到有效回复后更新反馈。

UART 要配置硬件方向控制，TX DMA 用 NORMAL、RX DMA 用 CIRCULAR，收发回调按 [UART 接口](../../BSP/uart_port/uart_port.hpp) 接好。总线接入步骤见 [Rs485Bus](../../BSP/rs485_bus/README.md)。不要让其他功能同时使用这个串口。

- `Im6014Motor(Rs485Bus& bus, uint8_t id, float max_output_nm) noexcept`
  - 创建时配置电机并登记到总线，默认停机；总线须先于电机构造。
  - 只提供这一种构造方式；需要调整减速比、初始模式等配置时，构造后调用 `init(const Config&)`，保持 ID 与构造时一致。
  - 参数非法时保持未初始化、不登记；设备表满或总线已经 `init()` 时触发运行时断言。
  - 电机 ID 由本类自行保存，同一条总线上的 IM6014 ID 不能重复，由调用方保证；注册后不要通过 `init()` 更改设备 ID。
- `bool init(uint8_t id, float max_output_nm) noexcept`
  - ID 范围 0～14，上限为非负数，单位 Nm。
  - 成功返回 `true`，清空命令和反馈，设为停机模式。
  - 参数非法返回 `false`，保留原状态。
- `bool init(const Config& config) noexcept`
  - 使用下面的完整配置重新初始化，ID 须与构造时一致，并检查返回值。
  - 成功时清空命令和反馈，并应用配置中的模式。
- `uint8_t id() const noexcept`
  - 返回电机 ID。尚未成功配置时为 `0xFF`。
- `void enable() noexcept`
  - 请求工作模式，下一次轮询该电机时发送。
- `void disable() noexcept`
  - 请求停机并清空目标，下一次轮询该电机时发送停机命令。
- `bool set_mode(Mode mode) noexcept`
  - `Im6014Motor::Mode::Foc` 与 `enable()` 一样，`Mode::Stop` 与 `disable()` 一样。
  - 支持的模式返回 `true`，其他值返回 `false`。
- `Mode get_mode() const noexcept`
  - 查看下一次打算发送的模式，不代表电机已经进入该模式。
- `bool set_output_command(const OutputCommand& command) noexcept`
  - 保存目标，例如开头的速度和阻尼命令，不改变使能状态，也不发送。
  - 前馈力矩会限制在配置上限内。
  - 非法数字、负的 kp/kd、超过协议能表示的范围时返回 `false`，保留旧命令。
- `const OutputCommand& get_output_command() const noexcept`
  - 查看当前保存的目标。
- `bool build_tx(std::span<uint8_t> output, std::size_t& size) const noexcept`
  - 把命令写进给定数组，至少留 20 字节。
  - 成功返回 `true`，并把实际长度写进第二项；失败返回 `false`，长度为 0。
  - 使用总线轮询时，由 `Rs485Bus::periodic()` 调用。
- `void on_rx(std::span<const uint8_t> bytes)`
  - 自己收发串口、不经过 Rs485Bus 时，把每次收到的原始字节传进来。
  - 允许分多次传入，收齐且检查通过后更新反馈。使用总线时由总线调用，不要再重复传。
- `void set_timeout_protection(bool enabled) noexcept`
  - 设置电机自身的一秒超时保护位，默认开启。
  - 修改后还要发送命令；它和主控的 `is_online()` 不是同一个状态。
- `uint8_t get_feedback_mode() const noexcept`
  - 查看电机回复中的实际模式。
- `bool is_timeout() const noexcept`
  - 查看电机回复的超时标志。
- `float get_winding_temperature() const noexcept`
  - 获取绕组温度，单位摄氏度。
- `float get_voltage() const noexcept`
  - 获取母线电压，单位 V。
- `uint32_t get_error_flags() const noexcept`
  - 获取电机反馈的故障标志，具体含义按电机手册查看。
- `uint8_t get_warning_flags() const noexcept`
  - 获取电机反馈的告警标志，具体含义按电机手册查看。

### Im6014Motor::Config

需要更改减速比、初始模式等选项时使用。下面都是默认值：

- `uint8_t id{0}`
  - 电机 ID，0～14。
- `float max_output_nm{0}`
  - 前馈力矩上限，单位 Nm。默认 0，也就是不允许非零前馈力矩；不是全部控制输出的总力矩上限。
- `float reduction_ratio{38.0f / 3.0f}`
  - 减速比，必须为正数。
- `Mode mode{Mode::Stop}`
  - 初始化后的模式，默认停机。需要允许输出时选 `Mode::Foc`。
- `bool timeout_protection{true}`
  - 是否开启电机自身的一秒超时保护。

### Im6014Motor::OutputCommand

命令里的位置、速度和力矩都按减速后的输出端填写，不用自己换算转子数值。未填写的项为 0。

- `float position_rad{0}`
  - 目标累计位置，单位 rad，和反馈使用同一个原点。
- `float speed_rad_s{0}`
  - 目标速度，单位 rad/s。
- `float torque_nm{0}`
  - 前馈力矩，单位 Nm，受 `max_output_nm` 限制。
- `float kp{0}`
  - 位置控制的刚度，单位 Nm/rad，必须非负。需要位置控制时设置。
- `float kd{0}`
  - 速度控制的阻尼，单位 Nm/(rad/s)，必须非负。例子通过它配合目标速度使用。

### MotorBase：两种电机都能读取的反馈

不需要自己创建 `MotorBase`。直接在 `motor1` 或 `im_motor` 上调用下面的方法。

- `bool is_enabled() const noexcept`
  - 查看软件是否允许输出，不代表电机已经转动。
- `bool is_online() const noexcept`
  - 在任务中调用。最近 100 毫秒内有有效反馈时返回 `true`，否则返回 `false`。
  - 返回 `false` 不会自动停机，是否停止输出要自己处理。
- `uint32_t get_last_feedback_ms() const noexcept`
  - 最近有效反馈的毫秒时间。`0xFFFFFFFFU` 表示还没有有效反馈。
- `float get_current_single_pos() const`
  - 输出端单圈位置，单位 rad。
- `float get_current_sum_pos() const`
  - 输出端累计位置，单位 rad。
- `float get_current_speed() const`
  - 输出端速度，单位 rad/s。
- `float get_current_torque() const`
  - 输出端力矩反馈，单位 N·m。C610/C620 按电流和名义力矩系数估算，不是经过负载标定的实测轴端力矩。
- `float get_current_temperature() const`
  - 温度，单位摄氏度。IM6014 这里是驱动器温度。
- `float get_raw_current_single_pos() const` / `float get_raw_current_sum_pos() const`
  - 获取转子侧单圈位置和累计位置，单位 rad。
- `float get_raw_current_speed() const`
  - 获取转子侧速度，单位 rad/s。
- `float get_raw_current_torque() const`
  - IM6014 返回转子侧力矩，单位 Nm；`C6x0Motor` 返回协议里的原始电流反馈值。

所有总线、协议设备和电机对象都要一直保留，不要临时创建后销毁。C620 型号的累计位置以首次反馈为起点；两次反馈间转子运动超过半圈时，累计圈数可能不准。反馈更新和控制访问不要在不同任务或中断里随意混用，需要由应用安排好同步。
