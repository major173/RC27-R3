# DMA 缓冲区和任务栈放在哪

新加一个串口，程序能编过，DMA 却搬不动数据，先看串口对象放在哪。这个工程里普通全局量和静态变量默认进 DTCM，DMA1 和 DMA2 不能直接访问。串口的收发数组就在对象里面，所以要把整个对象放进 D2。

[robot.hpp](../../APP/robot/robot.hpp) 里的气控串口就是这样放的。

```cpp
DMA_BUFFER_BSS(rs4851_port)
inline Rs485Bus::Port rs4851_port{huart2, {}};
```

## 选哪个宏

包含 [memory_map.h](memory_map.h)。下面的数据宏用在全局对象或静态变量的定义处。普通局部变量跟着任务栈走。没有特殊要求的小变量不用加宏。

| 数据 | 启动时清零 | 需要从 Flash 复制初值 |
| --- | --- | --- |
| DMA 直接读写的缓冲，D2，32 字节对齐 | `DMA_BUFFER_BSS(id)` | `DMA_BUFFER_DATA(id)` |
| 大数组、静态任务栈等，D1，8 字节对齐 | `RAM_D1_BSS(id)` | `RAM_D1_DATA(id)` |

`id` 会拼到输入段名后面，每个对象在整个工程里用一个独立的名字。通常就写变量名，重名时加模块前缀。这样不同的 `inline` 定义不会挤在同一个输入段里。旧代码的 `DMA_BUFFER`、`RAM_D1` 都是 BSS 的别名。

比如接收区上电清零，帧头要保留两个字节的初始值。

```cpp
#include "memory_map.h"
#include <cstdint>

DMA_BUFFER_BSS(r3_rx) static std::uint8_t r3_rx[256]{};
DMA_BUFFER_DATA(r3_head) static std::uint8_t r3_head[]{0xAA, 0x55};
```

别为了这两个字节把整个 1024 字节的发送区放进 DATA，Flash 里也会存一整份 1024 字节。大块缓冲只要预填几个字节时，放 BSS，启动 DMA 前再写进去。

## 链接时说空间不够

看[链接脚本](../../STM32H723XG_FLASH.ld)。D1 有 320 KB，[控制任务](../../APP/tasks/control_task.cpp)的栈就放在这里。D2 虽然有 32 KB，DMA 和以太网缓冲合在一起却不能越过 `0x30004000`，后面是 LwIP 的堆。碰到 `DMA/ETH buffers overlap` 先查刚加的串口实例和数组各占多少。

确实需要把函数搬到 ITCM 时，在返回类型前写 `ITCM_FUNCTION(id)`。它会进独立的 `.itcm_text.*` 段并禁止内联。可以用[离线检查](../../docs/validation.md)核对 ELF 里的内存段。
