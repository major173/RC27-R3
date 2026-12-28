# RS485 怎么轮询气控板

R3 的 RS485-1 接 [AirCTRL 节点](../../MODULE/air_ctrl/README.md)。默认配置看不到 485 波形很正常。[rs485_comm_task.cpp](../../APP/tasks/rs485_comm_task.cpp) 一开始就看 `air_enabled` 和 `inspect_air`。两个都关着，任务直接退出。

## 谁负责启动串口

[robot.hpp](../../APP/robot/robot.hpp) 里先有 `rs4851_port`，再有 `rs4851_bus`，最后才是 `air_ctrl_node` 和五个通道。**接收 DMA 由 `rs4851_bus.init()` 启动。** 在它前面再调一次 `start_receive_to_idle_dma()`，总线初始化时就可能一直碰到 `HAL_BUSY`。

`Rs485Bus::Port` 对应 `UartPortDma<128, 128, 256>`，依次是发送区、接收环形区、任务读的字节流，单位都是字节。USART2 设成 500000 bit/s、8N1，硬件 DE，发送 DMA 用 Normal，接收用 Circular。串口对象放[可供 DMA 访问的 D2](../memory_map/README.md)。

## 一轮通信做什么

通信任务大约每 1 ms 调一次 [`periodic()`](rs485_bus.hpp)。每次先读收到的字节，再考虑发下一帧，最多启动一次发送。返回 `true` 表示这次提交了一帧。返回 `false` 有可能还在发、等回复、没有可发的帧，或这次提交失败。判断节点在线要看通过校验的应答。

- 发送完成要等 UART 最后一位发完。需要回复时，从任务发现发送结束那一刻开始等。一直没收到数据，1 ms 后结束这次等待。
- 已经有字节进来，就从最后一次读到字节算，静默 1 ms 后才能再发。每次从流缓冲最多取 64 字节，可能多次交给同一个设备。
- 没有待回复的设备时，收到的字节会丢掉。总线只知道上一帧是问谁的，地址、长度和 CRC 由设备自己核对。1 ms 是这里轮询等待的时间，和节点的断线保护时间是两回事。

要查一条阀指令，按 [`Actuators::air()`](../../APP/robot/actuators.hpp)、`set_air()`、[`AirCtrlNode::build_tx()`](../../MODULE/air_ctrl/air_ctrl_node.hpp) 的顺序看。前面管本轮能不能开，后面才决定这次发 GET_INFO、PING 还是 SET_OUTPUTS。

## 有一条额外命令要发

其他任务可以调用 `add_rs485_msg(bytes, &node)` 排队。`node` 必须已登记。省略第二个参数就不等回复，设备也收不到这条命令的应答。队列能放 4 帧，每帧 1～128 字节，入队时复制。`true` 只表示排进去了，队满、长度不对或设备没登记都会返回 `false`。

只有通信任务消费这个队列。它先发队首，提交失败保留下次再试。队列空了才按登记顺序轮询，所以连续塞手动命令会挤掉正常的气控轮询。别绕开总线直接往同一个 UART 发。

## 再挂一个设备

继承 [Rs485Device](rs485_device.hpp)。基类不会替你登记，派生类要在构造时调用 `RUNTIME_ASSERT(bus.register_device(this))`。在 RTOS 资源初始化前把串口、总线和设备都建好，保证它们一直有效。

- 最多登记 16 个对象。同一个指针再登记一次仍成功。空指针、没空位或者总线已经启动后再加新对象会失败。协议地址是否重复要自己查。
- `build_tx(output, size) const noexcept` 把字节写进传入的空间。成功填实际长度并返回 `true`，失败把 `size` 清零并返回 `false`。组帧失败会跳到下一个设备，UART 提交失败则下次还试这一台。
- `on_rx(bytes)` 在通信任务里跑，同一帧可能被切成好几段。参考 [AirCTRL 的解析器](../../MODULE/air_ctrl/air_ctrl_protocol.hpp)把状态留在设备里。两个接口里的 `span` 都只能当场使用。跨任务读反馈要另做同步。

串口出错时，[UART 错误回调](../uart_port/README.md)会尝试重启一次接收，不会清空原来的字节流。若 `is_receiving()` 仍为假，总线就不会发新帧。先查串口错误计数和 DMA 状态，别把 `periodic()` 的返回值当作设备故障码。
