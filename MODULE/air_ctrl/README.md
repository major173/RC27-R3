# R3 的 AirCTRL 接口

一块节点板有 5 个信号口，每个口提供两路逻辑信号。节点、双路功率驱动板和泵阀是三种硬件。主板通过 RS485 通信，不能用串口给泵供电。

- [节点固件和接线](https://github.com/officialGitHubAdministrator/AirCTRL)及[通信协议](https://github.com/officialGitHubAdministrator/AirCTRL/blob/master/PROTOCOL.md)给出电气接口与应答定义。先核对手中固件版本。
- [对象绑定](../../APP/robot/robot.hpp)使用 USART2、一个 Rs485Bus、一块 AirCtrlNode 和五个逻辑通道。实际需几块驱动板由映射决定。
- [板端配置](../../APP/robot/robot_config.hpp)用通道号 1～5 和输出号 1～2 表示每条线。未装的泵用 `{0, 0}`。不允许两路阀复用同一位。
- [通信任务](../../APP/tasks/rs485_comm_task.cpp)独占通道与节点。它读取[本周期发送结果](../../APP/robot/actuators.hpp)，等待已启用 CAN 总线均提交成功。漏发、失败或上游请求满 10 ms 未更新时，本车已分配位请求全关。

## 主控与节点

USART2 使用 500000 bit/s、8N1、硬件 DE。接板载收发器的差分口，A/P 对 A/P，B/N 对 B/N，按节点资料连接信号参考地。串口 DMA 已由 TR2 的 BSP 管理。不要再自行启动一次 DMA。

| 节点通道 | 节点插座 | 逻辑位 OUT1 / OUT2 | 驱动板 |
| --- | --- | --- | --- |
| CH1 | J1 | 0 / 1 | 控制输入 J2 |
| CH2 | J8 | 2 / 3 | 同上 |
| CH3 | J10 | 4 / 5 | 同上 |
| CH4 | J11 | 6 / 7 | 同上 |
| CH5 | J12 | 8 / 9 | 同上 |

每个节点控制口 Pin3 = OUT1、Pin2 = OUT2、Pin1 = GND。对应双路板功率输出 OUT0/J4、OUT1/J5。按丝印看插头方向，驱动板的负载电源独立接入。核对泵启动电流、阀线圈电压、功率板额定值及保护。未分配的输出位不写入，建议本车节点独占。

## 线上帧

[air_ctrl_protocol.hpp](air_ctrl_protocol.hpp) 使用 TR2 FrameParser。小端数据，帧头 AA 55，CRC16/Modbus 覆盖版本至载荷末尾。节点地址为 1～8。SET_OUTPUTS 长 12 字节，正常 Status 回复长 24 字节，GET_INFO 回复长 30 字节。约每 100 ms 请求一次 Info，其余轮询周期发送输出或 PING。

[air_ctrl_node.hpp](air_ctrl_node.hpp) 按通道和分配掩码生成绝对状态。[回读校验](air_ctrl_feedback.hpp)决定何时允许输出。CRC、节点号或长度不合格的帧不能刷新在线状态。Status 有效期 40 ms，Info 有效期 500 ms。节点须处于 RUN，通信超时配置须在本车约定的 20～150 ms 内，被接管位的失联值须为零。占用通道不得开成互锁，未处理的当前故障或脉冲也会禁止驱动。历史超时位仍会上报。

- 两个气路开关均为 false 时，通信任务退出。总线不会主动关掉之前由别的设备打开的输出。
- `inspect_air = true` 只在负载隔离后使用。它会发送 INFO 和 PING，这些有效帧可能刷新节点看门狗。
- `air_enabled = true` 时，回读不满足条件就持续尝试清零分配位，不自动改写节点 ID、Flash、看门狗和互锁。
- 断线保护必须由节点本身执行。先在负载隔离状态下拔线、重启和断主控供电，分别检查输出。命令值、节点逻辑电平、泵实际建立压力、夹爪到位是四种不同的证据。

完整映射示例及遥控点检见[接线和上电顺序](../../docs/hardware.md)。
