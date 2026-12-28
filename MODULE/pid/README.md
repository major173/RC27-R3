# pid

假设我们要让电机保持 `10 rad/s`。每个控制周期读取实际速度，交给 PID 算出电流目标，再把电流交给电机驱动。

这里先演示计算部分，不直接控制电机。参数只用于展示写法，接入实际电机时需要按设备调整。

```cpp
#include "pid_controller.hpp"

// 放在函数外，整个程序运行期间保留。
PidController speed_pid{"motor1_speed", PidController::Config{
    .kp = 100.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .max_out = 5000.0f, // 本例把输出当成 mA，限制为 ±5000 mA
    .dead_band = 0.01f,
    .improvement = PidController::make_improvements({PidController::deadband_zero_output}),
}};

// 每个控制周期调用，measure_rad_s 传实际测得的输出端速度。
float update_speed(float measure_rad_s) {
    return speed_pid.calculate(measure_rad_s, 10.0f);
}
```

调用前需要先初始化 DWT 计时。本项目的 `robot::init()` 已经做了这一步；独立接入时，在硬件时钟设置好后、计算 PID 之前调用一次：

```cpp
Dwt::instance().init(SystemCoreClock / 1'000'000U);
```

在控制任务中持续调用 `update_speed()`，例如每 1 毫秒一次。第一次调用返回 0，从下一次开始计算。拿到返回值后，自己调用电机的 `set_output_command()` 和总线发送方法，接入方式见 [motor](../motor/README.md)。

### PidController

根据当前测量值和目标值，计算一次控制输出。例子中的 `speed_pid` 只负责计算，不负责读传感器、定时调用或发送电流。

- `PidController()`
  - 使用默认配置。默认参数和输出上限都是 0，需要配置后再使用。
- `explicit PidController(const char* name)`
  - 给控制器起名字，例如 `"motor1_speed"`。
  - 最多保存 31 字节，不是 31 个汉字。
- `explicit PidController(const Config& config)`
  - 创建时传入配置，不指定名字。
- `PidController(const char* name, const Config& config)`
  - 像开头一样，一次给出名字和配置。
- `float calculate(float measure, float ref, float feedforward = 0.0f)`
  - 第一项填实际测量值，第二项填目标值，别填反。
  - 两项要使用相同单位。例子里都用 rad/s。
  - 第三项是本次绝对前馈补偿量，与控制输出同单位，每次调用单独传入；省略时为 0，不沿用上次前馈。
  - 例如 `speed_pid.calculate(measure_rad_s, 10.0f, 200.0f)`，在反馈输出上叠加 200 mA；总输出仍参与滤波和 `max_out` 限幅。
  - 死区内采用 `deadband_hold_output` 或 `deadband_zero_output` 时不应用本次前馈；采用 `deadband_zero_error` 时按零误差正常计算并叠加本次前馈。
  - 返回本次输出，限制在 `-max_out～max_out`。输出按什么单位使用，由你的参数和后面的驱动接口决定。
  - 创建、初始化或重置后的第一次调用返回 0。
- `void configure(const Config& config)`
  - 换一套完整配置，并清空之前的计算状态。
  - 不要在另一个任务正调用 `calculate()` 时执行。
- `void reset()`
  - 清空计算状态，保留配置和已经记录的故障类型。
  - 下一次 `calculate()` 又从 0 输出开始。
- `void init()`
  - 清空计算状态，并清除故障记录，配置保留。
- `Config& config()` / `const Config& config() const`
  - 查看或修改当前配置。
  - 例如 `speed_pid.config().max_out.store(3000.0f);` 修改输出上限。
  - 读取一个值时可以写 `speed_pid.config().kp.load()`。不能把整个配置直接复制给另一个变量。
- `float output() const`
  - 查看最近一次输出，不重新计算。
- `float ref() const` / `float measure() const` / `float err() const`
  - 分别查看最近一次目标、测量值和参与计算的误差，通常误差是目标减测量值；采用 `deadband_zero_error` 时，死区内的误差为 0，目标和测量值仍保留原值。
- `float pout() const` / `float iout() const` / `float dout() const` / `float ffout() const`
  - 分别查看比例、积分、微分和前馈各自的输出。需要排查或记录时再读。
- `float dt() const`
  - 查看最近两次计算的间隔，单位秒。
- `uint16_t error_count() const` / `ErrorType error_type() const`
  - 查看错误计数和故障类型，需要先开启下面的 `error_handle`。
  - `PID_ERROR_NONE` 表示没有记录到故障，`MOTOR_BLOCKED` 表示记录了堵转判断。
  - 它只报告状态，不会自动停机。
- `const char* name() const`
  - 查看控制器名字。

控制器需要保留各周期之间的计算状态，不要在每次更新函数里重新创建。

PID 计算、重置和状态读取由应用安排好调用顺序，不要在不同任务里同时操作同一个控制器的计算状态。运行时通过 `config().kp.store()`、`config().ki.store()` 和 `config().kd.store()` 分别更新增益，不会清空计算状态；三个值不是一次整体替换，不要假定计算时一定同时看到一整组新参数。

### PidController::Config

先配置 `kp`、`ki`、`kd` 和 `max_out`，其他选项按需要再加。以下数值项都是 `std::atomic<float>`，创建时可以像开头一样直接填数；运行时用 `.store(值)` 修改、`.load()` 读取。不需要先学习这个类型的原理。

- `kp`、`ki`、`kd`（默认均为 0）
  - 比例、积分、微分参数，分别填写。
- `max_out`（默认 0）
  - 输出幅值上限。例子填 5000，输出最多为正负 5000。
  - 不改默认值就没有非零输出。
- `dead_band`（默认 0）
  - 允许的误差范围，单位和测量值一样。需要启用下面三个死区策略之一；未选择策略时，即使阈值为正也不启用死区。
  - 阈值为正且误差绝对值不超过它时执行所选策略；阈值非正时关闭死区，零误差也正常计算。
- `integral_limit`（默认 0）
  - 积分输出幅值上限。需要开启同名的选项才生效。
- `coef_a`、`coef_b`（默认均为 0）
  - 配合 `changing_integration_rate` 使用，`coef_a` 设正数，`coef_b` 设非负数，单位与误差相同。
  - 在积分继续推大误差时，误差不超过 `coef_b` 仍正常累积；再大时减弱，超过两者之和时暂停累积。
- `output_lpf_rc`、`derivative_lpf_rc`（默认均为 0）
  - 分别设置输出、微分输出的平滑程度，单位秒，设为非负数。
  - 分别配合 `output_filter`、`derivative_filter` 开启，数值越大平滑越强、响应越慢。
- `improvement`（默认全部关闭）
  - 选择下面的额外功能。不要直接填一个看不懂的整数，按下面的代码逐项开启。

声明配置时，用 `make_improvements()` 直接列出要启用的枚举，无需手动移位或按位或。支持 `constexpr` 初始化，传入空列表表示全部关闭：

```cpp
using enum PidController::Improvement;

static constexpr PidController::Config kSpeedConfig{
    .kp = 100.0f,
    .max_out = 5000.0f,
    .integral_limit = 1000.0f,
    .dead_band = 0.01f,
    .improvement = PidController::make_improvements({
        integral_limit,
        increment_of_out,
        deadband_hold_output,
    }),
};
```

运行时给速度控制加上积分限幅，并保留其他已启用的选项：

```cpp
speed_pid.config().integral_limit.store(1000.0f);
auto improvements = speed_pid.config().improvement.load();
improvements.set(PidController::integral_limit);
speed_pid.config().improvement.store(improvements);
```

### PidController::Improvement

用 `improvements.set(PidController::选项名)` 开启，用 `improvements.reset(PidController::选项名)` 关闭，最后写回 `improvement`。普通使用不必全开。

- `increment_of_out`
  - 改用增量式输出计算。按你的控制需求选择，默认关闭。
  - 反馈输出历史与前馈分开保存，本次前馈不会重复累加到反馈历史中。
- `trapezoid_integral`
  - 使用梯形积分方式，不需要额外参数。
- `changing_integration_rate`
  - 误差较大时减弱或暂停积分累积，同时配置 `coef_a`、`coef_b`。
- `derivative_on_measurement`
  - 微分部分使用测量值的变化，不使用目标值的变化。
- `derivative_filter`
  - 平滑微分输出，同时配置 `derivative_lpf_rc`。
- `integral_limit`
  - 限制积分输出，同时配置 Config 中的 `integral_limit`。
- `output_filter`
  - 平滑最终输出，同时配置 `output_lpf_rc`。
- `error_handle`
  - 开启堵转判断，通过 `error_type()` 查看，不会替你发送停机命令。
- `deadband_zero_output`
  - 死区内输出为 0，暂停积分累积，仅保留已有积分累计值，不继续输出积分值，也不应用本次前馈或输出滤波。
- `deadband_hold_output`
  - 进入允许误差范围时保持上一帧输出，暂停积分累积并保留积分累计状态；输出仍受 `max_out` 限制。离开范围后恢复正常计算。
  - 不在死区内重新计算或滤波输出，忽略本次前馈。
- `deadband_zero_error`
  - 死区内将参与计算的误差置为 0，继续执行 PID、前馈、滤波和限幅；参考值与测量值保持原值。

三个死区策略默认均关闭；同时启用多个时，优先级为 `deadband_hold_output` > `deadband_zero_output` > `deadband_zero_error`。

### Viewer 接入

需要在电脑上查看曲线、修改 PID 参数时，使用通用的 `viewer::Service`。`PidController` 内置 `viewer::Object`，构造时通过 `viewer::Binding<PidController>` 自动登记，不需要另建观测对象或手动注册。PID 和串口对象应具有静态存储期，并在开始通信前完成构造。

下面接续开头的 `speed_pid`，以 USART3 为例。应用中已有 USART3 对象时，直接绑定该对象；本项目已在 `APP/tasks/debug_task.cpp` 中接入，无需重复绑定或另建任务。

```cpp
#include "viewer.hpp"
#include "usart.h"

// 函数外创建，且早于 rtos_resource_init()。
DMA_BUFFER_BSS(viewer_uart)
UartPortDma<128, 128, 512> viewer_uart{huart3, {}};

// 串口初始化和 RTOS 资源创建完成后，在 Viewer 任务开始时调用一次。
void init_pid_viewer() {
    viewer::Service::bind(viewer_uart);
}

void update_pid_viewer() { // 绑定后，在同一任务中约每 1 毫秒调用
    viewer::Service::periodic();
}
```

UART 的 TX DMA 使用 NORMAL、RX DMA 使用 CIRCULAR，并接好项目的串口回调。`periodic()` 会启动或恢复已停止的接收，不必在上述示例中另行启动 RX。电脑端使用配套 Viewer，这里不需要自己拼接上位机消息。

- `static void bind(UartPortDma<128, 128, 512>& port)`
  - 传入已创建的 DMA 串口。发送、接收和接收流缓冲区分别为 128、128 和 512 字节。
  - 清空协议解析缓存、待发响应和监控通道选择；下一次 `periodic()` 检查并推进接收。
  - Viewer 独占接收流缓冲区。其他模块可以在同一任务中使用同一个 DMA 串口对象提交完整帧，发送忙时下轮重试。
- `static void periodic()`
  - 在同一个任务里周期调用，建议每 1 毫秒一次；使用内部毫秒时钟，不传时间戳。
  - 每轮最多消费 128 字节，处理请求、发送响应并更新监控数据；串口忙或响应队列满时，后续轮次继续处理。
  - 支持四个监控通道；选好通道后，约每 10 毫秒尝试发送目标值与测量值，响应优先于监控数据。

#### PID 参数与重置

Viewer 的五个参数槽位按以下顺序绑定，写入直接更新 PID 配置，不自动重置计算状态：

| 槽位 | Viewer 参数名 | PID 配置字段 |
| --- | --- | --- |
| 0 | `kp` | `kp` |
| 1 | `ki` | `ki` |
| 2 | `kd` | `kd` |
| 3 | `dband` | `dead_band` |
| 4 | `max` | `max_out` |

`dband` 只调整阈值，不会启用死区策略；策略仍由固件的 `improvement` 配置选择。`max` 调整输出幅值上限，设为 0 后没有非零输出。

服务拒绝包含 NaN 或无穷大的调参请求，当前 PID 绑定没有额外的参数范围校验。五个参数逐项原子写入，不保证控制任务同时看到一整组新值。

Viewer 的重置指令在临界区内调用 PID 的 `reset()`，保留配置和故障记录；下次计算返回 0。监控采样同样在临界区内读取目标值和测量值。应用自行调用其他状态接口时，仍需安排好与控制任务的访问顺序。

观测编号由服务按登记顺序分配，最多 255 个对象，`0xFF` 表示无效编号。应用直接持有并访问自己的 PID 对象。
