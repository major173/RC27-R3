# 程序停在 Error_Handler，先看谁报的错

在 Ozone 的 Watched Data 里加 `Asserter::source`。`file` 和 `line` 指向出错的地方，`expression` 是当时没通过的条件。直接去那一行看，比从 HAL 里往回翻快。

例如[每条 CAN 任务](../../APP/tasks/can_comm.hpp)启动时都会执行这一句。

```cpp
RUNTIME_ASSERT(bus.init());
```

如果看到 `expression` 是 `bus.init()`，接着确认哪条 CAN 在初始化、外设有没有启动、接收通知开没开。若两个字符串指针都是 `nullptr`、行号是 0，说明这里还没记到失败，其他代码也可能直接进了 `Error_Handler()`。

[宏的实现](asserter.hpp)在条件失败时先把文件名、行号和条件存下来，再调用 `Error_Handler()`。包含 `asserter.hpp` 就能用，不用另建对象。

[工程配置](../../CMakeLists.txt)里的 `ENABLE_RUNTIME_ASSERT` 默认开启。关掉以后要重新配置、编译。**即使关掉，条件表达式仍然会执行。** 上面的 `bus.init()` 还会跑，失败时却不再记录和停机。

断言留给初始化失败这类没法继续跑的情况。电机掉线、收到了坏包、投篮条件没齐，都有可能在正常使用中发生，要让调用方拿到错误并处理。
