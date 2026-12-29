# R3 上位机

## 打开工作台

在 VS Code 里运行 **R3 Workbench**，浏览器会自动打开。以后双击 **`build/court/index.html`** 就行。拷到另一台电脑也只需要这一个文件。生成时会带上已有的 `build/tests/mission.json`。离线文件不连接主板。

也可以从仓库根目录运行 `python host/upper.py`，打开[本机工作台](http://127.0.0.1:8765/)。不带参数时只提供同一个网页，不收发主板数据。用 `--model host/court/model.local.json` 可以加载自己保存的模型。网页模型只用于显示和计算，不会改实车参数。

在“投篮选点”里调车的位置、朝向和篮高，切到“三维场景”看效果。默认选国赛 2.43 m，调工作室训练筐时切到 2.40 m。路线长度和避障间隙看“导航测距”，七段运球路线看“技能运球”。换尺寸、导出地图和填写标定表的步骤见[场地和试投说明](court/README.md)。

## 看一轮任务回放

切到“任务回放”就能看已有数据，也能导入另一份 `mission.json`。想重新模拟一轮，运行 **R3 Offline Tests** 或下面这行命令。需要 Python 3.10 以上和本机的 C++23 编译器，找不到编译器时看[测试说明](../docs/validation.md)。

```powershell
python tests/check.py
```

跑完会更新 `build/tests/mission.json`，并重建 `build/court/index.html`。刷新离线工作台，或在已打开的工作台里直接导入新的 JSON 文件。

- 点“导航”，按几次下一帧。模拟车往前走，前轮接近零，左轮负转，右轮正转。
- 点“双拍”。两次推球、接球都走完后，拍球周期才到 2。主板靠动作计时，没装能确认篮球落地的传感器。
- 点“投篮”。这一帧下发 `#3`，车上最新回执可能还是 `#2 已完成`。向前走一帧，再看 `#3 执行中`。把速度调到 0.1×，能看到去程、G1、换向、回程、G2、停稳。
- `#3 已完成` 表示机构完成往返。篮球进没进，得看人或者相机的判定。

回放来自[上位机测试](../tests/test_upper.py)和[C++ 模拟器](../tests/simulator.cpp)。控制逻辑和固件共用，按键、篮筐观测、轮速和光电门信号由电脑模拟。模拟的尺寸、时间和转速不能用来配实车。

## 只看实车

电脑网卡按[网口说明](../docs/protocol.md)设置成 `192.168.10.10/24`，只留一个程序占用 UDP 9002。如果前面启动了默认工作台，先在终端按 Ctrl+C 结束它，再从仓库根目录启动监视服务。

```powershell
python host/upper.py monitor
```

打开或刷新[本机工作台](http://127.0.0.1:8765/)，切到“实车监视”。默认只监听 `127.0.0.1`，端口被占可以加 `--port 8780`。监视模式只收不发。回传中断或主板控制快照超过 100 ms 没更新，网页会隐藏旧数据。关网页不会停掉后台程序，结束时在终端按 Ctrl+C。

第一次接三台 C620，先保持动力关闭。逐个转轮，看网页里前、左、右轮的顺序和符号。查发射时看 G1、G2 电平和累计次数。看不懂哪一项挡住了发射，查[八项条件](../docs/shooting.md)。

## 接 ROS 2

在装有 `rclpy`、`std_msgs`、`geometry_msgs`、`nav_msgs` 的电脑上加载 ROS 2 环境，直接运行 Python 入口。节点名是 `r3_mission`。不需要为了上位机重编主板。

```bash
python3 host/upper.py ros
```

这条命令只发布状态。要看短程里程计，加 `--geometry 轮半径米 车中心到轮心距离米`，两个数用实测值。无桌面的机器可以加 `--no-web`。

| 话题 | 类型 | 什么时候有数据 |
| --- | --- | --- |
| `/rc/telemetry_json` | `std_msgs/msg/String` | 每 10 ms 发布状态，先看 `fresh`，再读 `telemetry` |
| `/rc/odom_high_rate` | `nav_msgs/msg/Odometry` | 填了几何参数，且收到三轮和 IMU 的有效新采样时发布 |
| `/r3/operator_json` | `std_msgs/msg/String` | 控制模式订阅，操作员按键和有球确认 |
| `/r3/target_json` | `std_msgs/msg/String` | 控制模式订阅，发射参考点到篮筐的水平距离和偏角 |
| `/r3/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 仅在启用导航且任务处于 `NAVIGATE` 时使用 |

`/rc/telemetry_json` 和网页的 `/api/state` 用同一组字段。`stage` 是上位机任务，`reason` 是终止原因，`command` 是本周期下发值，只收不发时为 `null`。`telemetry` 是[主板实测和回执](r3_link.py)，没收到时为 `null`。`mode`、`phase`、`result`、`fault` 用大写英文名字。`age_ms` 是距上次收到新快照的时间，和 `command.age_ms` 的图像年龄分开看。

里程计以第一帧为原点。三轮反解车体速度，IMU 给航向增量，位姿在 `odom`，速度在 `base_link`。掉线期间不补算位移。车轮打滑、被搬动都会造成误差，不能靠这份里程计认出篮筐或者恢复场地绝对坐标。

## 让上位机接管一轮任务

先完成[硬件点检](../docs/hardware.md)和[投篮标定](../docs/shooting.md)。当前下位机默认关闭动力，完整任务需要四组动力都已配置并启用。独立发射台仍走 [bench.py](bench.py)。

复制 [shots.example.json](shots.example.json) 为 `host/shots.local.json`。`hoop_mm` 是篮圈高度。`points` 里每行放一组 `[水平距离米, 命中的机械转速]`，至少两组，距离从小到大。文件里的空表故意不能启动。换篮高、换机构或调整出手点以后，重新标定。程序只在表内插值。

```bash
python3 host/upper.py ros --live --table host/shots.local.json
```

默认车已经到位。要先走到投篮点，命令后面加 `--navigate`。进程启动后先发全停同步会话，再发空 RUN 等遥控授权。操作员节点、视觉节点和可选的导航节点由现场接入。只有这一个进程负责往主板发包。

### 操作员怎么给按键

从终端或已同步的 `telemetry.session` 取本轮会话号。在操作员节点里按 50 Hz 左右发布下面的完整按键状态。`stamp_ns` 用采样时的 Unix 纳秒整数。按键只能用布尔值。

```python
msg.data = json.dumps(dict(
    session=session, stamp_ns=time.time_ns(),
    start=start, arrived=arrived, ball=ball, fire=fire, cancel=cancel,
))
operator_pub.publish(msg)
```

1. 摇杆回中，SE 自动，SA 释放，SD 先松再按住。看到 `AUTO` 后先让 `start`、`arrived`、`fire` 都松开，再按一次 `start`。
2. 有导航时，等 `NAVIGATE` 再送车体速度。`header.frame_id` 填 `base_link`，`header.stamp` 填速度生成的系统时间。`linear.x/y` 分别向前、向左为正，单位 m/s。`angular.z` 逆时针为正，单位 rad/s。其余分量填零。到位后持续送零速，三轮都不超过 2 rpm、角速度不超过 0.04 rad/s 时再按一次 `arrived`。
3. 双拍和装球按动作号等回执。进入 `AIM` 后由视觉给观测。确认实物有球才置 `ball`，等 `ready=0xFF` 后再按一次 `fire`。提前按住不会自动发射。
4. `cancel` 取消本轮。主板遥控接管、任务中操作员心跳中断、导航速度断流、主板控制快照或下行回执停止更新都会终止任务。各路超时窗口为 100 ms，视觉另算。结束后需新会话，不能靠旧输入自动续跑。遥控已接管时按[遥控说明](../MODULE/remote_controller/README.md)停车。

### 视觉怎么给篮筐

```python
msg.data = json.dumps(dict(
    session=session, stamp_ns=captured_ns, frame=frame_id,
    range_m=horizontal_distance, yaw_error_rad=yaw_error,
))
target_pub.publish(msg)
```

`captured_ns` 是拍摄时刻，不能在推理结束后再填当前时间。跨电脑时先校时。每张新图用递增的非零 32 位帧号。偏角已扣掉相机到发射轴的安装偏差，筐偏左为正。观测超过 75 ms 或距离超出标定范围时，停止转向微调。发射包重试沿用原图，最多 80 ms。检测不到篮筐就停止发观测，别用旧图刷时间。

## 想改哪一层

- [field.py](field.py) 生成离线工作台和场地文件。[court.py](rc_mission/court.py) 算投篮点、出手偏移和地图坐标。修改这里不会改变实车控制。
- [upper.py](upper.py) 选运行方式，管理网口和网页的生命周期。
- [ros_bridge.py](rc_mission/ros_bridge.py) 接话题，每 10 ms 收反馈、问任务要命令，再交给 [r3_link.py](r3_link.py) 打包。
- [control.py](rc_mission/control.py) 核对会话、按键、帧号和超时。[mission.py](mission.py) 决定下一步该做什么。
- [odometry.py](rc_mission/odometry.py) 做三轮反解。[workbench.py](rc_mission/workbench.py) 把场地、三维和遥测放进同一页。[web_server.py](rc_mission/web_server.py) 提供本机工作台和只读数据接口。
