# 任务在哪儿建，数据怎么传

在 [control_task.cpp](../../APP/tasks/control_task.cpp) 里，文件末尾这两行就把控制任务登记好了。

```cpp
RAM_D1_BSS(control_task)
rtos::Task<"r3_control", kControl, 3072 * 4, rtos::TaskPriority::High> control_task;
```

在调试器里找 C++ 对象用 `control_task`，看 FreeRTOS 任务列表找 `r3_control`。`kControl` 是无捕获的 `void()` lambda。第三项按**字节**写，这里留了 12288 字节栈，放在 [D1](../../BSP/memory_map/README.md)。最后是优先级。

## 为什么搜不到每个任务的创建代码

任务、队列、流缓冲和订阅者都要在资源初始化前构造，通常放在函数外面。构造时先登记，等 [`MX_FREERTOS_Init()`](../../Core/Src/freertos.c) 调用 [`rtos_resource_init()`](rtos_resource_init.cpp)，才依次建队列、流缓冲和任务。设备怎么启动，去看每个任务自己的开头。

[`Task`](rtos_task.hpp) 默认栈 1024 字节，最少 512 字节，本工程要求 4 的倍数。默认优先级 `Normal`。常用优先级从低到高依次是 `Idle`、`Low`、`BelowNormal`、`Normal`、`AboveNormal`、`High`、`Realtime`。别把 `Isr` 当任务优先级用。

想查资源有没有建成，看任务的 `handle()`，或查 `rtos::TaskManager`、`QueueManager`、`StreamBufferManager` 各自的 `get_count()`。订阅者内部的队列也会算进去。重复调用初始化不会重建已有资源，不要等系统跑起来才补登记。

## 控制任务 1 ms 一次，为什么网口不用排五条队

[网口任务](../../APP/tasks/host_comm_task.cpp) 每 5 ms 只取当时最新的车况。电脑只需要知道车现在在哪个阶段，积压一串旧状态反倒让它越看越慢。其他地方按要传的内容选。

| 要传的东西 | 工程里的做法 | 要留意什么 |
| --- | --- | --- |
| 最新一份回传或气控反馈 | [`robot::Snapshot<T>`](../../APP/robot/exchange.hpp) 的 `publish()`、`read()` | 一个写入者，临界区里复制整份数据。新值会覆盖旧值 |
| 有先后顺序的命令 | [`rtos::Queue<T, N>`](rtos_queue.hpp)，例如 [485 的待发队列](../../BSP/rs485_bus/rs485_bus.hpp) | N 表示条数。类型要能默认构造、能按字节复制 |
| UART 接到的一串字节 | [`rtos::StreamBuffer<N, TriggerLevel>`](rtos_stream_buffer.hpp) | N 表示字节数。一次读取可能只有半帧，交给[解析器](../frame_codec/README.md)拼 |
| 同一条消息要让几个任务各读一次 | [`rtos::Publisher<T>` 和 `Subscriber<T, N>`](pub_sub.hpp) | 主题名和类型都要一致。每个订阅者有自己的队列 |

**队列。** `put(item, timeout_ms)` 成功才算入队。`get()` 会拿走队首，`peek()` 只看，两者都返回 `std::optional<T>`。没拿到时先判断再取值。只有长度为 1 的队列支持 `overwrite()`，用新值顶掉旧值。

**字节流。** `send(bytes, timeout_ms)` 和 `receive_to(buf, timeout_ms)` 都返回实际字节数。只发进去一部分时，剩余字节要由调用方处理。`reset()` 清空旧数据，检查是否成功。容量至少为 `sizeof(configMESSAGE_BUFFER_LENGTH_TYPE)`。触发值范围 1～N，默认 1，控制积累多少字节才唤醒正在等的任务。需要阻塞等待时，给同一个流安排一个写入者、一个读取者。

**订阅。** `publish(message)` 不等待，满的队列会跳过，返回成功投递的订阅者数量。订阅者用 `receive(timeout_ms)` 取走自己的那一份。`topic_id()` 返回字符串视图，主题名用非空、一直有效且不会被改写的字符串。

## 等一个周期和等一条消息，单位不同

| 调用 | 单位和含义 |
| --- | --- |
| `rtos::now_tick()`、`rtos::now_ms()` | 分别读系统节拍、毫秒数。32 位计数会回绕，算间隔用无符号相减 |
| `rtos::delay(n)` | 从现在起等 n 个 tick。等 5 ms 写 `rtos::delay(rtos::ms_to_ticks(5))` |
| `rtos::delay_until(tick)` | 等到指定的绝对节拍。已经到点就返回。周期任务先记本轮开始时间，再加周期 |
| 队列、订阅和流缓冲的超时 | **毫秒**，默认 0 立即返回。`rtos::wait_forever` 表示一直等 |

R3 的节拍频率是 1000 Hz，1 tick 恰好等于 1 ms。`ms_to_ticks()` 只做换算，不足一个节拍的部分会舍去，永久等待值转为 `portMAX_DELAY`。中断里超时只能填 0，优先级还要符合 FreeRTOS 的 FromISR 限制。

## 两个地方都要改同一份数据

读一组要同时更新的数，可以像 [robot_io.cpp](../../APP/robot/robot_io.cpp) 一样，在小作用域里建 `const rtos::CriticalSection guard;`。[这个对象](rtos_utility.hpp)会按任务或中断环境进入临界区，支持嵌套，提前返回也会恢复原来的中断状态。任务里等调度器启动后再用。临界区里别等消息、延时或做耗时计算。

如果拿不到锁可以下次再试，参考 [CAN 发送](../../BSP/can_bus/can_bus.hpp)用 [`AtomicLock`](atomic_lock.hpp)。`try_acquire()` 成功才可以操作，所有退出路径都要 `release()`。`is_locked()` 只告诉你看它的那一刻忙不忙。
