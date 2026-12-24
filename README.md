# 全向小车自主导航

上位机运行 ROS 2 Humble。MID-360 同时提供点云和内置 IMU，DALIO 输出里程计。建图使用 Scan Context 和 iSAM2，先验定位使用 small_gicp。预设路线由 Nav2 MPPI Omni 连续跟踪，单目标和受阻路段交给 SmacPlanner2D 规划。键盘和导航共用一条 USB 速度通道。C 板负责实体使能、急停检测、全向轮解算和独立超时保护。

[USB V1 交接文档](docs/usb_protocol.md) · [C 板固件](NavigationCar/README.md) · [依赖与来源](dependencies/README.md)

## 1. 构建与检查

在 Ubuntu 22.04、ROS 2 Humble 环境下，先按[依赖说明](dependencies/README.md)安装所需软件包。首次获取项目时执行 `git clone https://github.com/CodeOne0101/NavigationCar.git ~/NavigationCar_ws`。

首次构建或修改代码后运行以下命令。

```bash
cd ~/NavigationCar_ws
bash scripts/build.bash
source scripts/setup.bash
ros2 launch bringup navigation.launch.py --show-args
```

每个终端都要在工作空间根目录执行 `source scripts/setup.bash`。脚本会加载本地 SDK、编译产物和默认地图路径。内存较小时可用 `BUILD_JOBS=1 WORKERS=1 bash scripts/build.bash`。使用上述构建脚本可避免 colcon 扫描 `NavigationCar/` 内的固件示例。键盘按键表来自 `ros-humble-teleop-twist-keyboard`。

**未指定 `port` 时不启动 USB 桥。** 此时可以在独立 ROS 域内观察速度话题。所有导航模式都会发布 ROS 速度，请避免同域内有其他底盘订阅。仅靠加载路线不会启动任务。

## 2. 接车前修改

| 文件 | 现场核对 |
|---|---|
| [mid360.json](src/perception/sensors/config/mid360.json) | 将 `host_net_info` 中的各个 IP 改为上位机有线网口地址，将 `lidar_configs[0].ip` 改为雷达地址。示例为 `192.168.1.50` 和 `192.168.1.116`。驱动外参保持零 |
| [vehicle.yaml](src/bringup/config/vehicle.yaml) | 测量运动中心离地高度、车体包络半长和半宽、雷达光心相对运动中心的 XYZ 和安装角。前、左、上为正，单位米和弧度 |
| [vehicle.yaml](src/bringup/config/vehicle.yaml) | 设置先验起点 `initial_pose`、障碍物高度、低速上限、停车和减速余量。静态 TF、里程计、建图投影和代价地图共用该标定 |
| [USB V1 本地使能版](docs/usb_protocol.md) | 确认 16 字节协议、实体使能、急停、授权号、速度方向和掉电保护。先禁用电机输出检查状态 |

车体到 IMU 的平移由雷达安装位姿和 `lidar_in_imu` 推算。只在一个地方填写安装外参。默认内参来自 DALIO 的 MID-360 配置。检查静止时 `/sensors/imu/data` 的加速度模长约为 9.81 m/s²，角速度接近零。启动时保持静止直到 `/odometry/status` 为 `TRACKING`。若点云滞后或朝向不符，先查时钟、IP 和安装外参。

车头位于 1、2 号轮之间。左前、右前、右后、左后依次为 1、2、3、4 号轮。雷达 X 朝前、Z 朝上，默认 `lidar_rpy` 为零。雷达平移仍要实测，车体外廓尺寸与下位机轮心距分别标定。

## 3. 手推与键盘建图

默认不打开串口。底盘允许自由滚动时可以手推采图，也可以在具备实时雷达和里程计时观察键盘输出。

```bash
ros2 launch bringup navigation.launch.py mode:=mapping site:=maps/site_01
```

完成第 5 节实车检查后，电动建图在上面命令末尾加 `port:=/dev/ttyACM0`，按实际设备替换端口。另开终端运行键盘，四种模式共用此入口。

```bash
cd ~/NavigationCar_ws
source scripts/setup.bash
ros2 run mission keyboard
```

等里程计和近场观测有效，实车还需先关闭再打开实体使能。按 **回车** 申请键盘控制，看到“键盘已就绪”再操作。“USB 已关闭”表示只输出 ROS 速度。使用英文输入法，大写键按住 Shift。

| 按键 | 动作 |
|---|---|
| `i` / `,` | 前进 / 后退 |
| `J` / `L` | 左移 / 右移 |
| `U` / `O` / `M` / `>` | 左前 / 右前 / 左后 / 右后 |
| `j` / `l` | 逆时针 / 顺时针自旋 |
| `u` / `o` / `m` / `.` | 前进左转 / 前进右转 / 后退左转 / 后退右转 |
| 空格 / `q` 或 Ctrl+C | 零速等待 / 退出并释放控制 |

键盘平移为 0.15 m/s，自旋为 0.30 rad/s，再按整车上限限幅。终端依赖系统按键连发，首次按住可能先点动一次。150 ms 没有新方向指令就归零，键盘断开或心跳中断超过 250 ms 则结束控制。只运行一个键盘终端，不要直接向 `/cmd_vel` 发速度。

键盘控制期间拒绝 RViz 和 YAML 任务。导航途中按回车先取消导航，确认停车并重新使能后再按回车申请键盘。切回导航时退出键盘，重新使能并下达新任务。任一控制源都可用 `/mission/cancel` 取消。紧急情况使用独立硬件急停。

在 RViz 检查 `/mapping/global_map` 和 `/map`。低速绕场一周，回到起点，退出键盘并停稳后在另一终端执行以下命令。

```bash
ros2 service call /mapping/save std_srvs/srv/Trigger '{}'
```

每次启动只保存一次。未调用服务时，正常按 Ctrl+C 退出也会保存已有有效地图。已有目录会被拒绝，下一次请用新目录名。结果包括 `global_map.pcd`、`map.pgm`、`map.yaml`、`metadata.yaml` 和优化前后关键帧轨迹。二维栅格从关键帧的优化位姿和点云射线生成，灰色为未知区域。

## 4. 导航

先选一种方式启动。下面的命令均保留 USB 关闭状态。

```bash
# 加载已保存的场地，定位后执行地图坐标路线
ros2 launch bringup navigation.launch.py mode:=prior site:=maps/site_01 route:=routes/prior.yaml

# 将接收任务时的位置和朝向固定为路线原点
ros2 launch bringup navigation.launch.py mode:=odom route:=routes/rectangle.yaml

# 同时更新 SLAM 地图和导航，使用新的输出目录
ros2 launch bringup navigation.launch.py mode:=slam site:=maps/site_02 route:=routes/slam.yaml
```

- `prior` 可用 RViz 的 **2D Pose Estimate** 修正初始位姿，等待 `/localization/status` 为 `CONFIRMED`。起点与地图偏差太大时先重设初始位姿。
- **2D Goal Pose** 向 `/goal_pose` 发送一个单独目标。使用 RViz 时可以省略 `route`。目标使用 RViz 当前固定坐标系，`odom` 模式下为 `odom`，其他模式为 `map`。
- YAML 路线在 [routes](routes/) 中。按实际场地修改，`mode` 必须匹配。用米表示 `x/y`、弧度表示 `yaw`。途经点 `pass` 半径 0.20 m，停车点 `stop` 默认朝向为 0，要求位置误差不超过 0.10 m、角度误差不超过 5° 并持续停稳 0.25 s。末点必须为 `stop`。仅 YAML 的 `odom` 坐标相对任务起点。
- 检查定位、点云和代价地图后，在另一终端启动或取消任务。任务启动时会重新读取 YAML。任务执行中要换目标，先取消。

```bash
ros2 service call /mission/start std_srvs/srv/Trigger '{}'
ros2 topic echo /mission/status
# 需要取消时执行
ros2 service call /mission/cancel std_srvs/srv/Trigger '{}'
```

正常段按直线插值，曲线路段可布置多个途经点。障碍短时占道时让行，持续占道时规划到下一未过路点之前的可达回接点。无图远目标按已观测范围分段推进。持续 15 s 无进展则结束任务。避障依据当前观测，不做运动预测。

## 5. USB 联调和实车运行

1. 查找稳定设备路径 `ls -l /dev/serial/by-id/`。在电机禁用、实体使能关闭时可单独执行 `ros2 run usb_bridge usb_bridge --ros-args -p port:=/dev/ttyACM0`，从另一终端观察 `ros2 topic echo /chassis/status`。用实际端口替换示例，关闭单独的桥后再启动整车。
2. 默认固件锁定，预计 `grant=0`、`fault` 的 bit0 为 1。下位机负责人先配置并验证使能与急停接线，再架空核对轮序、极性、减速比和限流。上位机核对车体外参、限速与保护措施后才将车辆配置中的 `calibrated` 设为 `true`。整车启动仅在 `input:=live`、真实时钟、标定完成且指定端口时允许打开串口。
3. 在隔离场地安排专人负责急停。先保持使能关闭，启动下方命令。确认定位、雷达和底盘状态正常后，打开实体使能，检查 `mode=2`、`grant≠0`、`motors=15`、`fault=0`，再发起任务。无遥控时 `flags.bit0=0` 是正常状态。

```bash
ros2 launch bringup navigation.launch.py mode:=prior site:=maps/site_01 \
  route:=routes/prior.yaml port:=/dev/ttyACM0
```

C 板必须先回传非零授权号。上位机发全零使能帧，收到本轮对应的 `ack` 和 `flags.bit1=1` 后才会发运动速度。桥按 20 Hz 发令，状态或确认连续 200 ms 无进展时撤权。任务结束、数据失效或断联后，需关闭再打开实体使能并发起新任务。现有固件靠电机反馈时效判定掉线，尚未直接监测动力电压。保持 USB 供电时单独验证动力断开和恢复，确认旧指令不会使车辆重新起步。

键盘 `/teleop/velocity` 或控制器 `/nav/velocity` → 任务互斥与限速 → `/nav/limited` → Collision Monitor → `/cmd_vel` → USB 桥。保护半径按车体半对角线加余量计算，近场观测半径 1.4 m。默认 0.30 m/s 和 0.50 rad/s 是配置初值。测得前后、横向和斜向制动距离、延迟与盲区后再决定限速。

## 6. 调试与记录

| 输入参数 | 用途 |
|---|---|
| `input:=live` | 默认，启动 Livox 驱动、内置 IMU 适配和 DALIO |
| `input:=raw` | 不启动驱动，外部提供 `/livox/lidar` 的 CustomMsg 和 `/livox/imu` 的原始 Imu |
| `input:=sensors` | 直接接收适配后的 `/sensors/lidar/points` 和 `/sensors/imu/data` |
| `input:=processed` | 使用外部里程计和机体点云。纯建图可直接回放同刻 `/odom` 与 `/odometry/cloud_body`。键盘与导航还需对应 TF、里程计状态和适配后的雷达点云 |

无显示器加 `rviz:=false`。录包回放加 `use_sim_time:=true`，在另一终端执行 `ros2 bag play <录包目录> --clock 100`。回放禁用 USB，两个终端使用相同的独立 ROS 域。

```bash
# 实车时可单独记录关键话题，目录名不能重复
ros2 bag record -o output/run_01 /livox/lidar /livox/imu /odom /tf /tf_static \
  /odometry/status /localization/status /perception/obstacle_status \
  /mission/reference /mission/path /mission/actual /mission/status /cmd_vel /chassis/status
```

每次任务自动在 `output/runs/` 保存 CSV。列包括用时、路点序号、实测位姿、到当前参考线段的距离、里程计车体速度、近场净距、运行状态和事件。近场净距是由点云估算的矩形车体间距，`nan` 表示无近场回波，不能据此判定无障碍。相同场地、路线和参数的轮次放在同一组统计。

```bash
python3 scripts/results.py output/runs/*.csv
```

当前仓库不含实车标定结果、场地地图或成绩。首轮验收请记录接管、断电恢复、移动障碍、回线与提速结果。
