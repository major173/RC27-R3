# 上下位机分工与 R3 UDP v1

[工程入口](../README.md) · [C++ 帧定义](../MODULE/host_comm/host_comm_protocol.hpp) · [Python UDP 接口](../host/r3_link.py) · [任务示例](../host/mission.py)

## 如何选用 TR2 的两种控制方式

本地 TR2 的 `origin/feature/auto-mission`（022804e）含分机构字段、夹爪预设步骤与单轴目标。`feature/auto-mission-passthrough`（e07d184）把 8 个轴目标、阀使能和阀状态交给上位机。两条分支都有参考价值。当前工程以后一条的固件框架为底，沿用 UDP、静态硬件绑定、遥控接管、下位机周期任务和设备驱动。

底盘速度属于连续指令，适合上位机周期更新。拍球推杆、夹爪、发射双电机和回程必须按本车传感器事件切换，因此只接收一次动作请求。网络抖动不会直接延迟门信号的采集。任一环节的人工停止、离线和超时仍优先处理。

| 上位机负责 | 下位机负责 |
| --- | --- |
| 相机识别或定位，时间戳、目标筛选、相机到发射参考点外参 | CRSF 解码、IMU、两只光电门、两个伸缩限位、编码器、电机反馈与节点应答 |
| 路径规划，世界速度变换为车体系速度，投篮前完成方向修正 | 三轮逆运动学、速度限幅、VESC 电转速换算、C610 速度控制 |
| 选篮高、查实测表求目标机械 rpm，发独立动作号 | 判定许可、检查目标与实测状态，锁存本次转速，监控去程、减速、回程和停稳 |
| 依据动作回执推进两次拍球、装球、瞄准、单投，记录落点和命中 | 按动作更新泵阀，验证节点的逻辑输出与超时配置，禁止重复执行，输出状态与原因 |

当前提供 Python 参考端和任务函数。它们接收已求出的相对距离、角差和帧时间，没有接入某款相机、ROS 话题或场地定位设备。`Mission` 从已到达可投位置开始，提供小角度转向修正，跨场导航要由实际定位和规划系统提供。HWT101 单独不能算出到篮筐的水平距离。

## 接入顺序

1. 电脑配置 `192.168.10.10/24`，单个程序绑定 UDP 9002，向 `192.168.10.20:9001` 发包。板子向同一电脑的 9002 发送遥测。实时任务与只读监视器不能同时独占这个端口。板端只收指定 IP 和源端口。
2. 新进程生成非零 session。每个报文递增 tx_seq，第一帧必须是全停。板子回显 session 后，发 RUN、零速度、无动作。建议 10～20 ms 更新一次。遥测目标周期 5 ms，控制周期 1 ms。Python 接口会排空短时积压并丢弃倒序、重复包，只交付最新有效反馈。
3. 遥控在线，SA 释放，SE 自动，摇杆回中，先释放 SD 再按住。确认 mode = Auto。启动拍球须另给新动作号，发射还需要独立的操作确认。
4. 心跳序号与动作号分离。需要重发时只增加 tx_seq，保持 action_id。下位机拒绝旧心跳和乱序帧，动作被拒也会消耗该号。正在执行时发无动作 RUN 表示继续心跳。更换为另一个新动作号会中止并报 Busy，不缓存第二个动作。
5. 收到相同 session、相同 action_id、result = Done 才推进任务。Rejected 查看 fault 与 ready，纠正后用新号。Aborted 先解除许可排查，不自动续投。发 flags = 0、动作和速度全零可撤销自动请求。
6. 150 ms 没有新的合格指令，自动模式停机。超时或重启后要重新同步。重复包不能延长有效期。上位机示例 100 ms 无新遥测也终止本次流程。遥控和 IMU 反馈有效期各约 50 ms。遥控接收机自身必须正确配置失控保护，持续发出的冻结摇杆值无法由纯串口超时识别。

## 字段

全部小端，float 为 IEEE 754 二进制 32 位。结构体按自然对齐排列，C++ 静态检查尺寸与关键偏移。R3 不兼容旧 TR2 的 56/64 字节报文。切换固件和主机需成对进行。

### 下行 52 字节

| 字节偏移 | 类型与字段 | 含义 |
| --- | --- | --- |
| 0、2、3 | u16 head、u8 version、u8 flags | 0xA357，版本 1。bit0 RUN、bit1 有效观测、bit2 已人工或传感确认有球 |
| 4、8 | u32 session、tx_seq | 会话和心跳号 |
| 12、16 | u32 action_id、observation_id | 单次动作号、独立观测号。新图像才能更新观测号 |
| 20、22、23 | u16 age_ms、u8 action、u8 reserved | 从采集到发包的年龄、动作枚举、保留零 |
| 24、26 | u16 hoop_mm、u16 reserved2 | 篮高毫米。传球使用 0。保留零 |
| 28、32、36 | f32 cmd_vx、cmd_vy、cmd_wz | 前正、左正、逆时针正，m/s、m/s、rad/s |
| 40、44、48 | f32 range_m、yaw_error_rad、launch_rpm | 发射参考点到目标的水平距离、角误差、输出端机械转速 |

动作值为 0 无动作、1 收回寻内限位、2 伸出、3 单拍、4 双拍、5 装球并让位、6 投篮、7 传球。0 必须用动作号 0。传球与投篮共用往返机构，传球需自行提供经验证的传球转速和目标观测。传球不使用投篮标定表。

### 上行 100 字节

| 字节偏移 | 字段 | 含义 |
| --- | --- | --- |
| 0、2、3 | head、version、power | u16 0x53AC、u8 1、u8 使能配置。power 的 bit0～3 为底盘、伸缩、气路、发射 |
| 4、8、12、16、20 | 五个 u32 | session、板端 tx_seq、最新有效 rx_seq、uptime_ms、action_id |
| 24、26 | 两个 u16 | flags、ready，见下表 |
| 28～31 | 四个 u8 | mode、phase、result、fault |
| 32～35 | 四个 u8 | online、limits、bounces、air_state。bounces 记录最近一次拍球流程完成的命令周期数 |
| 36、38、40、42 | 四个 u16 | 气路请求、节点逻辑电平、节点故障、通信看门狗 ms |
| 44、48 | 两个 u32 | G1、G2 的累计中断次数。它们是原始事件，并非有效投篮次数 |
| 52～71 | 五个 f32 | 前、左、右轮机械 rpm，发射 A/B 实测机械 rpm |
| 72、76、80、84、88 | 五个 f32 | 双电机目标 rpm、行程 m、伸缩输出轴累计 rad、航向 rad、角速度 rad/s |
| 92、96 | 两个 f32 | 最近一次有效 G1 时刻的两台电机反馈 rpm |

| 字段 | 从 bit0 开始的顺序 |
| --- | --- |
| flags | 遥控在线、SE 自动、SA 暂停、SD 许可、摇杆接管、主机新鲜、气控回报合格、固定台架、气路点检 |
| ready | 双电机在线且静止、原位门和编码器、伸缩避让及气路状态、车身静止、瞄准、确认有球、篮高和转速范围、本地允许 |
| online | 前轮、左轮、右轮、伸缩、发射 A、发射 B、行程编码器、IMU |
| limits | 内限位、外限位、去程门电平、回程门电平、已编译伸缩输入、已编译发射输入 |

`ready = 0xFF` 表示八项发射条件均满足。Python 使用 `Ready.ALL` 表示这个值，独立台架确认前使用 `Ready.ALL & ~Ready.BALL`。`power` 仅表示编译许可，实际运行状态看 `mode` 与 `result`。

[遥测生成](../APP/auto_mission/telemetry.cpp)使用当次反馈和仲裁后的目标，`tx_seq` 在网络任务发送前填写。`air_requested` 是仲裁请求，后续的 CAN 提交和气控节点检查仍可撤销输出。`air_actual` 来自节点回报。诊断 `CanTx` 时，查看 `robot::actuators` 的 `m_pending` 和 `m_failed`。位 0、1、2 分别对应 CAN1、CAN2、CAN3，`m_pending` 在单个周期内从使能集合逐步清零。具体枚举见 [robot_types.hpp](../APP/robot/robot_types.hpp) 与 [Python 解析器](../host/r3_link.py)。

## 用上位机接口

```python
from r3_link import Link, Command
from mission import Mission, Observation, ShotTable

# points 来自同一篮高、同一机构的实测数据，距离升序。
link = Link()
plan = Mission(link.session, ShotTable(hoop_mm, points))
```

在上位机自己的定时器里保留最新的有效遥测和采集时间。使用 `time.monotonic()` 统一电脑时基。`start` 是开始两次拍球的按钮，`fire` 是最后的单投确认，按住不产生新触发。`ball` 是本次有球证据。

```python
# 每个周期更新，不要将同一张图的时间和帧号改成当前时间。
report = link.receive(timeout=0.01)
if report is not None:
    last_report = report
cmd = plan.step(now, last_report, observation, start=start, ball=ball, fire=fire, cancel=cancel)
link.send(cmd)
```

循环开始前将 `last_report` 设为 None，`now` 在本次收包后取 `time.monotonic()`。观察对象为 `Observation(frame, captured, range_m, yaw_error_rad)`，没有可靠测量时传 None。退出前在 finally 内发送 `Command()` 并关闭 socket。这个片段展示接入位置，完整的无硬件运行例见 [test_end_to_end](../tests/test_host.py)。严禁将测试表用到实车。
