# 气泵和电磁阀怎么接

最容易看串的两个插座是 J4 和 J5。**节点板的 J4/J5 接 485，双路驱动板的 J4/J5 接负载。** 主板只发指令，泵和阀的电流从驱动板走。

## 先认板，再插线

下面按 [AirCTRL 项目](https://github.com/officialGitHubAdministrator/AirCTRL)里的板子写。先核对手里这版的丝印、插头方向和额定值。接线前断电泄压，确认泵的启动电流、阀线圈电压、驱动板额定电流、线径和保险。气控板用 24 V，主控板的供电另查主板资料。

1. 从主板 RS485-1 接到节点板 J4 或 J5。节点端 Pin 1 是 P/A，Pin 2 是 N/B，按板卡说明接参考地。节点电源接 J3 或 J6 的 24 V XT30。SW2 管总线终端。
2. 从节点的 CH1～CH5 里选一个信号口接双路驱动板 J2。节点口 Pin 3 为 OUT1，Pin 2 为 OUT2，Pin 1 为 GND。
3. 驱动板单独从 J1 或 J3 的 XT30 接 24 V。节点 OUT1 控制驱动板 J4，OUT2 控制 J5。把驱动板 SW1、SW2 拨到信号控制侧。拨在强开那边，程序发关也没用。

| 节点通道 | 节点插座 | OUT1 在回传里是哪一位 | OUT2 在回传里是哪一位 |
| --- | --- | --- | --- |
| CH1 | J1 | 0 | 1 |
| CH2 | J8 | 2 | 3 |
| CH3 | J10 | 4 | 5 |
| CH4 | J11 | 6 | 7 |
| CH5 | J12 | 8 | 9 |

## 两个阀到底配几个泵

看实际管路。旧车留下了夹爪和推杆两个控制信号，凭这两根线判断不出有几个泵。下面是三种可选接法，仓库里的四个输出还都空着。

在 [robot_config.hpp](../../APP/robot/robot_config.hpp) 的 `air` 里填 `{通道, 输出}`。例如 `{2, 1}` 就是 CH2 的 OUT1，回传看 bit 2。`{0, 0}` 表示没接。`node` 填节点地址，范围 1～8。

| 接法 | `claw_valve` 夹爪阀 | `push_valve` 推杆阀 | `claw_pump` | `push_pump` | 双路板 |
| --- | --- | --- | --- | --- | --- |
| 共用一个泵 | `{1,2}` | `{2,2}` | `{1,1}` | `{1,1}` | 2 块 |
| 各用一个泵 | `{1,2}` | `{2,2}` | `{1,1}` | `{2,1}` | 2 块 |
| 外面供气，只控阀 | `{1,1}` | `{1,2}` | `{0,0}` | `{0,0}` | 1 块 |

[`AirMap::demand()`](../../APP/robot/config_types.hpp) 按得电张爪、得电推出处理。哪个阀要开，就同时开它的泵。共泵时任一阀请求供气，泵就开。两个阀要各占一路，不能和泵混用。若实物得电夹紧、用双电控换向阀、带储气罐或靠真空吸球，先理清断电后机构会怎么动，再改这段逻辑和[拍球时序](../../APP/ball_handler/ball_handler.cpp)。

## 第一次试气路

**先断开泵和阀，用指示负载试。** 所有电机保持关闭。下面几个开关都在 `robot_config.hpp` 里，改完要重新编译下载。

- 默认 `inspect_air` 和 `air_enabled` 都关着，[通信任务](../../APP/tasks/rs485_comm_task.cpp)直接退出。它连“全关”也不会发。上一个控制器留在节点里的状态要单独确认。
- 只开 `inspect_air`。看 `robot::air_feedback.data` 里节点状态、通信超时和故障。此时只发 GET_INFO 和 PING，但两种包都可能刷新节点看门狗。分别试拔掉 485、重启、断开主板电源，看节点能否自己关掉输出。
- 填好映射，关 `inspect_air`，同时开 `air_enabled` 和 `air_checkout`。切手动，摇杆和 SC 回中，松开再按住 SD。SC 低测夹爪，高测推杆，每次最多 200 ms，回中才能再触发。试完关掉 `air_checkout`。动作细节见 [air_check.hpp](../../APP/ball_handler/air_check.hpp)。

拿共泵接法举例，单测夹爪时应该亮 bit 0 和 bit 1，即 `0x003`。单测推杆时亮 bit 0 和 bit 3，即 `0x009`。`air_requested` 是主控想开的位，`air_actual` 是节点回报的位。两边对得上，仍要单独确认气压和气缸位置。

## 连拍两次时，哪些灯该亮

还是拿上面共用一个泵的接法举例。对照 [ball_handler.cpp](../../APP/ball_handler/ball_handler.cpp)，整轮动作里 `air_requested` 应该能看到下面几种值。

| 阶段 | 请求 | 这时机构在干什么 |
| --- | --- | --- |
| `Extend`、`Settle` | `0x000` | 伸到外限位，确认到位后再等 200 ms |
| `Push` | `0x00B` | 泵和两个阀都开，张爪、推出。`push_ms` 默认 200 ms |
| `Catch` | `0x003` | 推杆阀先关，泵和夹爪阀还开着。`catch_ms` 默认 330 ms |
| `Gap` | `0x000` | 关泵、关阀。第一次拍完等 `gap_ms`，默认 1000 ms，再从 `Push` 开始第二次 |

装球走另一套顺序。先收回到内限位，等 200 ms，再张爪放球。张爪 200 ms 后开始伸出，整个 `Clear` 阶段仍要张着爪，等到了外限位才关阀。

每换一个阶段，主板都要等节点回报的逻辑输出和当前请求一致。40 ms 内还对不上就报 `Air`。刚切换阶段的那一帧可能还带着上一段的输出，结合前后几帧一起看。

## 串口有数据，阀却不动

先看 [`Feedback::ready()`](air_ctrl_feedback.hpp)。Status 距今要小于 40 ms，Info 小于 500 ms。节点要在 RUN，通信超时设在 20～150 ms，分给这台车的输出失联时必须归零，不能开脉冲和通道互锁。历史超时位 `0x0002` 会保留，其余故障位会挡住输出。

再看 [`Actuators::air()`](../../APP/robot/actuators.hpp)。本轮启用的 CAN 任务还没全发完、有发送失败，或者主控目标已经 10 ms 没更新，气路请求都会变成零。[节点驱动](air_ctrl_node.hpp)只改分给本车的位，反馈不合格时对这些位发零，不改节点地址、Flash 或看门狗。尽量让这台车独占节点。

### 抓包看哪几个字节

USART2 用 500000 bit/s、8N1、硬件 DE。接收 DMA 由 [RS485 总线](../../BSP/rs485_bus/README.md)启动一次。帧头 `AA 55`，多字节数按小端排，CRC16/Modbus 从版本算到载荷末尾。SET_OUTPUTS 共 12 字节，Status 24 字节，Info 30 字节。[这里有一条完整的 SET_OUTPUTS 样帧](../frame_codec/README.md)。

大约每 100 ms 查一次 Info，其余轮次发输出或 PING。长度、CRC 或节点号不对的包不会刷新在线时间。逐字节对照[节点协议](https://github.com/officialGitHubAdministrator/AirCTRL/blob/master/PROTOCOL.md)和[本车解析代码](air_ctrl_protocol.hpp)。
