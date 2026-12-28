# 在 CAN 上找一台设备

拿发射机构的编码器举例。分析仪能看到 `0x003`，车上却没有 `travel_m`，先确认它发在 **CAN3，标准数据帧**。发射电调也接 CAN3，但回的是扩展帧。ID 数字对了，帧类型选错，回调一样收不到。

[robot.hpp](../../APP/robot/robot.hpp) 里和编码器有关的两行是

```cpp
inline CanBus can3_bus{hfdcan3};
inline CanEncoder travel_encoder{can3_bus, 0x003};
```

总线先建，设备后建。工程里已经有这两个对象了。查反馈从 [CanEncoder](../../MODULE/encoder/can_encoder.hpp) 往下看，最终由 [TravelEncoder](../../MODULE/encoder/travel_encoder.hpp) 取出 `data[3..6]` 并换算行程。

## 一帧反馈从哪儿进来

1. CubeMX 初始化外设后，[CAN 任务](../../APP/tasks/can_comm.hpp)调用 `bus.init()`。标准帧进 FIFO0，扩展帧进 FIFO1。成功后再调用不会重复启动。没有对应的 HAL 句柄会返回 `false`，底层过滤器或外设启动失败会进 `Error_Handler()`。
2. [HAL 接收回调](can_bus.cpp)通过 `instance_by_index(0/1/2)` 找到 CAN1/2/3，再用 `process_rx_interrupt()` 读空对应 FIFO。这里只分发经典 CAN 数据帧，长度 0～8 字节。临时数组有 64 字节是为了让 HAL 能先把帧读出来。
3. [`CanDevice::match_rx()`](can_bus.hpp) 默认同时比对 ID 和帧类型。匹配后在中断里调用 `on_rx(rx_id, data, len)`。先查长度，再解码或复制，别保存 `data` 指针。编码器至少需要 7 字节，连续 40 ms 没收到有效位置就离线。

默认固件在 `init()` 后退出这条总线的发送任务，接收中断还在。Ozone 里找不到 `can3_comm_task` 在运行，也能收到编码器反馈。

## 加设备时注意什么

继承 `CanDevice`，构造时传 `CanDevice(bus, rx_id, is_extid)`，基类会登记自己。每条总线最多 8 个设备对象。总线只保存指针，设备和句柄要一直活着，别在一个临时函数里建完就返回。

- 同一指针重复登记不多占位置。空指针、表满、启动后加设备、同一总线上相同类型的重复 ID 都会失败。构造时失败会触发[断言](../../MODULE/asserter/README.md)。
- `id()`、`is_ext_id()` 查的是接收配置。要用 `set_can_id()` 就在开中断前改，自己检查有无冲突。一个对象接多个 ID，可参考 [C6x0Bus](../../MODULE/motor/c6x0.hpp) 重写 `match_rx()`。每个匹配的对象都会收到回调。
- 只接收的设备也要实现 `build_tx(CanBus&)`，直接返回 `true` 即可。要发指令的设备看 [VescMotor](../../MODULE/motor/vesc_motor.hpp)，接收 ID 和发送 ID 分开算。

## 发帧时最容易写反的返回值

`CanBus::ClassicPack` 里填 `m_id`、`m_type` 和 `m_data[8]`。标准 ID 最大 `0x7FF`，扩展 ID 最大 `0x1FFFFFFF`。这里固定发 8 字节，不足的部分要按协议填好。

| 调用 | 成功的返回值 | 成功说明什么 |
| --- | --- | --- |
| `bus.add_can_msg(frame)` | **0** | HAL 接受了这一帧 |
| `device.build_tx(bus)` | `true` | 这个设备本轮需要发的帧都提交了 |
| `bus.periodic()` | `true` | 初始化过，所有设备本轮都成功，包括没有设备的情况 |

所以驱动里要写 `return bus.add_can_msg(frame) == 0;`。返回 1 时看 ID、类型、发送锁、`hardware_tx_queue_empty_size()` 和 HAL 错误。这里不等空位，也不缓存失败帧。一个设备失败后还会继续处理其他设备，已经提交的帧撤不回来。

报 `CanTx` 时还得查[三个任务有没有赶上同一个周期](../../docs/validation.md)。`g_can_error_state` 只保留最近一次错误状态回调的事件，三路共用。查是哪一路出错还要看各自的 HAL 句柄。这里没做故障自动恢复，电机有没有收到命令要看[电调反馈](../../MODULE/motor/README.md)。
