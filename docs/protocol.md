# 上位机怎么跟车通信

**开车要一直发速度，拍两下球只下一个动作。** 电脑负责路线和朝向，每 10～20 ms 更新一次指令。夹爪什么时候松、推杆什么时候收、发射碰到光电门怎么换向，都交给主板每 1 ms 自己判断。主板每 5 ms 往回发一次状态。

R3 沿用了 TR2 的网口和任务写法。R3 下行 52 字节、上行 100 字节，不能混用 TR2 的报文。要接 ROS 2 或跑网页回放，先看[上位机说明](../host/README.md)。要自己打包，按下面这两个文件对。

- [C++ 收发结构和检查规则](../MODULE/host_comm/host_comm_protocol.hpp)
- [Python 打包、解包和收发](../host/r3_link.py)

## 先让电脑收到车上的数

| 哪一端 | 固定 IP | 本地 UDP 端口 |
| --- | --- | --- |
| 电脑 | `192.168.10.10/24` | `9002` |
| 主板 | `192.168.10.20/24` | `9001` |

配好电脑网卡，在仓库根目录运行下面这条。它只收不发，按 Ctrl+C 退出。

```powershell
python host/r3_link.py
```

能看到 `power=0` 说明收到了默认固件的回传。要跑任务或台架脚本，先关掉监视器，它占着 9002。自己写程序也要从 9002 发出去，板子会检查来源 IP 和端口。只把目的端口填成 9001，让系统随机选本地端口，主板会丢包。

## 从上电到第一条动作

1. 电脑生成一个非零 `session`。先发全停包 `Command()`，等主板回传同一个 `session`。没等到就继续发全停，每一包都要换新 `tx_seq`。
2. 发带 RUN 的空指令，三个速度为零，`action` 和 `action_id` 都为零。此时把[遥控器](../MODULE/remote_controller/README.md)切到自动，SA 松开，摇杆回中，SD 先松再按住。看到 `mode=Auto` 才能下动作。
3. 要连拍两次，发 `DoubleDribble`，例如 `action_id=1`。回包丢了就重发同一个动作号。收到同一会话的 `#1 Done` 且 `bounces=2`，再发 `#2 Load`。`bounces` 数的是程序走完的拍球周期。球到底有没有落地还要看实物。
4. 装球、让位做完，电脑用新图像对准篮筐，查[投篮表](shooting.md)。等车停稳、有球、`ready=0xFF`，再由操作员确认，发 `#3 Shoot`。收到这一次的 `Running` 后，只需继续发无动作的 RUN 心跳。等 `#3 Done` 才算机构回到原位。
5. 退出自动流程时发全停包，再关闭连接。若已经用摇杆接管，停车要靠遥控器松 SD 或按 SA。

最容易写错的是把每个包都当成新动作。假设 `tx_seq=41` 的双拍没等到回包，下一包用 `tx_seq=42`，`action_id` 仍然是 1。图像也是一样的道理，同一张图重发十次，`observation_id` 仍然只有一个，`age_ms` 要随时间增加。

| 看到什么 | 怎么处理 |
| --- | --- |
| `Rejected` | 看 `fault` 和 `ready`。被拒的编号已经用掉，排查后要用新编号 |
| `Busy` | 机构还在动又收到了新动作，当前动作中止。主板不会替你排下一条 |
| `Aborted` | 松 SD，检查机构停在哪、为什么停。不要靠重发旧动作让它接着走 |
| `LinkLost` | 查同一会话里有没有持续收到递增的心跳。换会话或超时以后重新从全停开始 |
| 电脑看见上一条 `Done` | 先对 `session` 和 `action_id`。旧动作的完成回报不能推进当前任务 |

同一会话只收更新的 32 位序号，允许自然回绕。旧会话还在线且持有 RUN 时，新会话不能抢走控制权。重复包和乱序包都不会刷新计时。

主板 150 ms 没收到合格的新指令就会在自动模式停机。Python 的 `Mission` 同步后 100 ms 没收到新回传就结束任务。遥控和 IMU 的有效期各约 50 ms。

## 接自己的相机和操作界面

[mission.py](../host/mission.py) 默认从投篮位置开始。它会做两次拍球、装球、转向微调和一次投篮。用 ROS 2 时可以加 `--navigate`，由外部导航节点先给速度。[整车入口](../host/upper.py)会检查按键、导航速度、主板运行时间和指令回执。下面的代码仅说明直接调用任务的顺序，实车接入优先用整车入口。

在 `host/` 下导入下面的类。`points` 用同一篮高、同一机构实测的 `(距离米, 机械转速)`，至少两个点，按距离严格递增。`run` 里的 `inputs` 由你的应用每 10～20 ms 提供一组输入。定义这个函数不会连车，实际调用时会发指令。

```python
import time
from mission import Mission, Observation, ShotTable, Stage
from r3_link import Command, Link


def run(hoop_mm, points, inputs):
    table = ShotTable(hoop_mm, points)
    link = Link()
    plan = Mission(link.session, table)
    last = None
    try:
        for obs, start, ball, fire, cancel in inputs:
            report = link.receive(timeout=0.0)
            if report is not None:
                last = report
            cmd = plan.step(time.monotonic(), last, obs, start=start,
                            ball=ball, fire=fire, cancel=cancel)
            link.send(cmd)
            if plan.stage in (Stage.DONE, Stage.STOPPED):
                return plan.stage, plan.reason
    finally:
        try:
            link.send(Command())
        finally:
            link.close()
```

每轮要按时给 `inputs` 一组数据，等不到相机也要发心跳。`obs` 填 `Observation(frame, captured, range_m, yaw_error_rad)`，没有可靠目标就传 `None`。`captured` 用和 `time.monotonic()` 一致的秒数，取拍摄时间。扣掉安装偏角后，目标偏左为正。`Mission` 接受的图像最多 75 ms，发射重发仍按原图计时，超过 80 ms 或失去有球确认就终止。

`start` 和 `fire` 都要有一次新的按下，提前按住不会等条件齐了自己启动。`ball` 表示本次确有球，`cancel` 随时取消。整套 `Mission` 要求四组输出都启用，一次会话只跑一轮。动作等待满 10 秒还没完成，这个示例就会退出，原因记在 `plan.reason`。想先在电脑上走通这段，直接看 [`test_end_to_end`](../tests/test_host.py)，里面的模拟参数别带到车上。

## 抓包对照

以下是 UDP v1，偏移从 0 开始。多字节数都用小端，`u8/u16/u32` 是无符号整数，`f32` 是 IEEE 754 单精度浮点数。表里的字段名按 C++ 写。

### 电脑发给主板，52 字节

| 偏移 | 类型 | 字段 | 填什么 |
| --- | --- | --- | --- |
| 0、2、3 | u16、u8、u8 | `head`、`version`、`flags` | `0xA357`，版本 1。bit 0 运行、bit 1 观测有效、bit 2 确认有球 |
| 4、8 | u32 × 2 | `session`、`tx_seq` | 会话号、电脑发包序号 |
| 12、16 | u32 × 2 | `action_id`、`observation_id` | 动作号、图像编号 |
| 20、22、23 | u16、u8、u8 | `age_ms`、`action`、`reserved` | 图像年龄、动作编号、填零 |
| 24、26 | u16 × 2 | `hoop_mm`、`reserved2` | 篮高毫米、填零。传球的篮高填 0 |
| 28、32、36 | f32 × 3 | `cmd_vx`、`cmd_vy`、`cmd_wz` | 车体前、左、逆时针为正，单位 m/s、m/s、rad/s |
| 40、44、48 | f32 × 3 | `range_m`、`yaw_error_rad`、`launch_rpm` | 水平距离、水平偏角、输出轴目标转速 |

动作编号从 0 到 7 依次是无动作、收回、伸出、单拍、双拍、装球并让位、投篮、传球。无动作用 `action_id=0`，其余动作必须用非零号。传球也走同一个往返机构，目标观测和转速要单独准备，别直接套投篮表。

全停包的 `flags`、动作、动作号和速度都填零。有效观测要带非零图像编号和正距离。协议允许的速度绝对值上限是平移每轴 5 m/s、自转 10 rad/s，距离 0～30 m，偏角绝对值不超过 3.142 rad，转速 0～2800 rpm。实车受[机构配置](../APP/robot/robot_config.hpp)进一步限制。

### 主板回给电脑，100 字节

| 偏移 | 类型 | 字段 | 看什么 |
| --- | --- | --- | --- |
| 0、2、3 | u16、u8、u8 | `head`、`version`、`power` | `0x53AC`，版本 1，编译时启用的输出组 |
| 4、8、12 | u32 × 3 | `session`、`tx_seq`、`rx_seq` | 会话号、主板发包序号、主板最新接受的电脑发包序号 |
| 16、20 | u32 × 2 | `uptime_ms`、`action_id` | 主板运行时间、当前回报的动作号 |
| 24、26 | u16 × 2 | `flags`、`ready` | 遥控和运行状态、发射条件 |
| 28～31 | u8 × 4 | `mode`、`phase`、`result`、`fault` | 模式、阶段、结果、原因 |
| 32～35 | u8 × 4 | `online`、`limits`、`bounces`、`air_state` | 设备在线、限位、拍球周期数、节点状态 |
| 36、38、40、42 | u16 × 4 | `air_requested`、`air_actual`、`air_faults`、`air_timeout_ms` | 主板请求、节点逻辑输出、节点故障、节点通信超时 |
| 44、48 | u32 × 2 | `gate_out_count`、`gate_home_count` | G1、G2 累计中断次数，不能当投篮次数 |
| 52、56、60 | f32 × 3 | `wheel_rpm` | 前、左、右轮转速 |
| 64、68 | f32 × 2 | `launch_rpm` | 发射 A、B 实测转速 |
| 72、76、80 | f32 × 3 | `target_rpm`、`travel_m`、`reach_rad` | 发射目标转速、行程米、伸缩输出轴累计弧度 |
| 84、88 | f32 × 2 | `yaw_rad`、`gyro_rad_s` | 航向角、角速度 |
| 92、96 | f32 × 2 | `gate_rpm` | 本次有效过 G1 时两台电机的反馈转速 |

| 字段 | 从 bit 0 开始，依次表示 |
| --- | --- |
| `power` | 底盘、伸缩、气路、发射 |
| `flags` | 遥控在线、SE 自动、SA 暂停、SD 按住、摇杆接管、上位机指令未超时、气控回报合格、固定台架、气路点检 |
| `ready` | 双电机停稳、在原位、机构让位、车身静止、瞄准、有球、篮高距离转速合格、本地允许。[每一位的判法](shooting.md) |
| `online` | 前轮、左轮、右轮、伸缩、发射 A、发射 B、行程编码器、IMU |
| `limits` | 内限位、外限位、G1 电平、G2 电平、已配置伸缩输入、已配置光电门 |

Python 里的 `wheels`、`launch`、`yaw`、`gyro` 分别对应上表的 `wheel_rpm`、`launch_rpm`、`yaw_rad`、`gyro_rad_s`。模式和故障编号查 [robot_types.hpp](../APP/robot/robot_types.hpp)，状态位在哪儿填查 [telemetry.cpp](../APP/auto_mission/telemetry.cpp)。`tx_seq` 在网络任务发包前才填。气路请求发出去之前还要过 CAN 发送检查和[节点检查](../MODULE/air_ctrl/README.md)，所以请求和回读可能不一样。
