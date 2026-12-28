# 串口数据从哪儿读

车上有四个串口已经分给了具体任务。调试时先找负责读它的任务。给同一个 `huart` 再建一个对象，会在登记时撞上[断言](../../MODULE/asserter/README.md)。

| 句柄 | [车上的对象](../../APP/robot/robot.hpp) | 谁在用 | 波特率 |
| --- | --- | --- | --- |
| `huart2` | `rs4851_port` | [气控总线](../rs485_bus/README.md) | 500000 |
| `huart3` | `uart3_debug_port` | [日志任务](../../APP/tasks/debug_task.cpp)，只发日志 | 115200 |
| `huart6` | `uart6_port` | [遥控接收机](../../MODULE/remote_controller/remote_controller.hpp) | 420000 |
| `huart10` | `uart10_port` | [IMU](../../APP/imu/imu.hpp) | 115200 |

## 收到半包，下一半在哪

以 IMU 为例。[`Imu::Port`](../../APP/imu/imu.hpp) 是 `UartPortDma<0, 128, 256>`。第一个 0 表示这里不用 DMA 发数据。接收端有一块 128 字节的循环 DMA 数组，还有一块 256 字节的流缓冲给任务读。

DMA 往 `m_rx_buffer` 里循环写。半满、传输完成或串口空闲时，[回调](uart_port.cpp)里的 `size` 表示 DMA 当前写到的位置。驱动从上次的位置开始算出新数据，绕回开头时拆成尾部和头部两段，再交给 `m_rx_stream_buffer`。同一位置不会重复交付，半传输事件里偶尔出现的 `size=0` 会跳过。

任务每次拿到的字节数和协议包长没有固定关系。一段里可能有两帧，也可能只有半帧。让同一个[解析器](../../MODULE/frame_codec/README.md)接着吃下一段，别在每次读取前把它清空。

| 任务想怎么读 | 调用 |
| --- | --- |
| 现在有多少读多少，不等 | `port.m_rx_stream_buffer.receive_to(buf, 0)` |
| 最多等 10 ms | `port.m_rx_stream_buffer.receive_to(buf, 10)`，遥控和 IMU 都这样读 |
| 一直等到有数据 | `port.block_for_received_chunk(buf)`，没开流缓冲时直接返回 0 |

三个模板参数按发送区、接收区、接收流缓冲的字节数排列，默认都是 0。最后一个为 0 时没有流缓冲，可以接 `on_receive_to_idle_chunk`。同一条流只让一个任务读。

## 加一个 DMA 串口

1. 在 CubeMX 里开 UART 和 DMA 中断，RX 选 Circular，TX 选 Normal。用到哪侧就配置哪侧。会调用 FreeRTOS 的中断要检查优先级。
2. 用 [`DMA_BUFFER_BSS`](../memory_map/README.md) 把整个 [`UartPortDma`](uart_port_dma.hpp) 对象放进 D2。构造时传 HAL 句柄和回调表，不装回调就传 `{}`。管理器最多登记 12 个对象，靠句柄地址分发中断。对象要比中断和任务活得久，不能复制、移动。
3. 等外设和 RTOS 资源就绪，让使用它的任务启动接收。`start_receive_to_idle_dma()` 只启动一次，接收中再调会返回 `HAL_BUSY`。接在 `Rs485Bus` 上的串口由总线启动。遥控和 IMU 在自己的 `init()` 里用 `restart_receive_to_idle_dma()` 停旧接收、清掉流里的旧字节再重启。

## 发出去没有

`start_transmit_dma(msg)` 和 [`start_transmit_it(msg)`](uart_port_it.hpp) 都先复制到端口自己的发送区，不替你排队。调用返回后可以复用原始数据。长度超过发送区返回 `HAL_ERROR`，前一帧没发完会遇到 `HAL_BUSY`。收到 `HAL_OK` 表示启动成功，最后一位发完要等 UART 的 TC 回调，届时才解锁并增加 `transmit_complete_count()`。

只想收固定长度时，也可以用 `UartPortIt<TxSize, RxSize>`。`start_receive_it(n)` 只收这一次，超过接收区大小就失败。完成后从 `m_rx_buffer` 取走这 n 个字节，再安排下一次接收。

[公共接口](uart_port.hpp)还有阻塞的 `transmit(msg, timeout)` 和 `receive(buf, timeout)`，超时按 HAL 毫秒传入。长度会转成 16 位，调用前自己限制在 65535 字节以内。`abort_all_receive()` 和 `abort_all_transmit()` 同步中止，发送中止成功会解锁。这些阻塞操作都留在任务里。

## 没收到数据时

- `handle()` 取 HAL 句柄，`is_receiving()` 和 `is_transmitting()` 看是否还在工作。`is_in_error()` 看当前错误，`error_count()` 看历史错误回调次数。后者和发送完成次数都是 32 位计数，允许回绕。
- 若 `m_rx_stream_dropped_bytes` 在涨，说明任务没来得及读。流缓冲会留下塞得进去的前半段，剩下的字节计入丢失量。代码里并发读这个数用 `std::atomic_ref`。查任务有没有阻塞、缓冲是否太小。
- DMA 出错时会释放发送锁、停 DMA、清串口错误标志。有接收区时尝试重开一次，流里的旧字节还在。需要丢弃残包时，在接收任务里重启并重置相应的解析状态。不能只看当下的错误码。

自己装回调时看 [`UartPort::Callbacks`](uart_port.hpp) 和[分发顺序](uart_port_manager.hpp)。`on_transmit_complete` 管发送完成，`on_receive_complete` 管定长接收，`on_receive_to_idle_chunk` 给新增字节，`on_receive_to_idle_event` 给事件和写入位置，`on_error` 给原始错误码。它们都在中断里跑。回调里借到的字节随时会被 DMA 覆盖，要留就马上复制。跨任务共享的状态用原子量或队列，别在中断里等数据。
