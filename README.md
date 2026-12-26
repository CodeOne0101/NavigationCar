# 全向小车自主导航

基于 ROS 2 Humble 的四轮全向小车项目。MID-360 提供点云和内置 IMU 数据，DALIO 估计车体运动，Nav2 规划路径并控制全向移动。上位机通过 USB CDC 发送车体速度，RoboMaster C 板负责授权、全向轮解算和电机控制。

[项目架构](#architecture) · [编译与配置](#setup) · [建图与保存](#mapping) · [导航与路线](#navigation) · [键盘控制](#keyboard) · [USB 联调](#usb) · [录包与回放](#recording) · [参数与排查](#reference)

| 想完成的任务 | 启动模式 | 地图与坐标 | 操作入口 |
|---|---|---|---|
| 首次到场，手推或键盘采图 | `mapping` | 生成新地图，使用 `map` | [检查传感器并保存地图](#mapping) |
| 在已有地图上重复跑路线 | `prior` | 读取已保存的地图，使用 `map` | [先验地图导航](#prior) |
| 从当前车位出发走矩形 | `odom` | 无需地图，YAML 路点相对任务起点 | [起点相对导航](#odom) |
| 在未知场地边建图边导航 | `slam` | 实时生成地图，使用 `map` | [在线 SLAM 导航](#slam) |

> **首次调试请断开下位机 USB，先[编译并配置](#setup)，再[手推建图](#mapping)。** 省略 `port` 时不会启动 USB 桥，键盘和导航仍可发布 ROS 速度。确保同一 ROS 域内没有其他底盘订阅 `/cmd_vel`。

<a id="architecture"></a>

## 一、项目架构

```text
NavigationCar_ws/
├── src/                              # ROS 2 上位机
│   ├── bringup/                      # 统一启动入口
│   │   ├── launch/navigation.launch.py
│   │   ├── config/vehicle.yaml       # 车体尺寸、雷达外参、限速与初始位姿
│   │   └── rviz/navigation.rviz      # 地图、障碍物、路线与轨迹视图
│   ├── interfaces/msg/               # 里程计、定位、障碍物和底盘状态
│   ├── perception/                   # 感知与定位
│   │   ├── sensors/                  # MID-360 点云、逐点时间及内置 IMU 适配
│   │   ├── dalio/                    # DALIO + MultiMap 激光惯性里程计
│   │   ├── cloud_filter/             # 高度过滤、障碍物与近场点云
│   │   ├── registration/             # small_gicp 点云配准
│   │   ├── loop_closure/             # 回环检测接口与 Scan Context 插件
│   │   ├── mapping/                  # 关键帧、iSAM2 优化、三维点云和二维栅格
│   │   └── localization/             # 先验点云定位与初始位姿修正
│   ├── navigation/
│   │   ├── mission/                  # YAML 路线、RViz 目标、键盘接管与任务记录
│   │   └── nav2_config/              # SmacPlanner2D、MPPI Omni、代价地图和碰撞监测
│   └── usb_bridge/                   # USB CDC 收发、零速握手、限速与超时撤权
├── NavigationCar/                    # RoboMaster C 板固件，独立编译
│   ├── Application/                  # 控制循环、安全检查与状态回传
│   ├── Config/chassis_config.h       # 底盘参数、台架或实体使能、输出锁定
│   ├── Modules/                      # USB 协议、控制会话、运动学和电机 PID
│   └── MDK-ARM/                      # Keil 工程
├── dependencies/                     # Livox SDK2、livox_ros_driver2、small_gicp
├── routes/                           # 三种导航模式的示例路线
├── scripts/                          # build.bash、setup.bash、results.py
├── docs/usb_protocol.md              # 上下位机接口与联调清单
├── .local/                           # 本机雷达与车辆配置
├── maps/                             # 每个场地一套地图
└── output/                           # 任务 CSV、录包与测试结果
```

`.local/`、`maps/` 和 `output/` 保留在本机，首次克隆后按需生成。

- **定位**　DALIO 发布 `/odom` 和 `odom → base_link`。建图时由 `mapping` 发布 `map → odom`，先验导航时由 `localization` 发布。相对导航直接使用 `odom`。
- **导航**　多路点路线沿相邻路点的连线跟踪。单目标或路段受阻时由 SmacPlanner2D 规划，MPPI Omni 输出纵向、横向和旋转速度。
- **控制**　`mission` 在键盘 `/teleop/velocity` 和导航 `/nav/velocity` 中选择一路。键盘按指令轨迹检查近场，导航由 Nav2 避障。Collision Monitor 对两种模式的 `/nav/limited` 独立做贴身停车检查，输出 `/cmd_vel`，再由 USB 桥发给 C 板。

[启动文件](src/bringup/launch/navigation.launch.py) · [依赖与源码来源](dependencies/README.md) · [USB V1 交接文档](docs/usb_protocol.md) · [C 板固件](NavigationCar/README.md) · [轮组布局](NavigationCar/Docs/omni_layout.md)

<a id="setup"></a>

## 二、编译与配置

### 1. 首次获取和编译

使用 Ubuntu 22.04、ROS 2 Humble 和 Bash。先按[依赖说明](dependencies/README.md)安装系统软件包。已有工作区可跳过克隆，车载机使用 `~/MHD-Car_ws` 时，将下文的 `~/NavigationCar_ws` 换成该路径。

```bash
git clone https://github.com/CodeOne0101/NavigationCar.git ~/NavigationCar_ws
cd ~/NavigationCar_ws
bash scripts/build.bash
```

[构建脚本](scripts/build.bash)先将 Livox SDK 安装到工作区，再编译 `src/` 和 `dependencies/`，不扫描下位机工程。修改源码后重新运行构建命令。

| 场景 | 在工作区根目录执行 |
|---|---|
| 常规构建 | `bash scripts/build.bash` |
| CMake 4 构建 Livox SDK 时提示旧版本兼容性已移除 | `CMAKE_POLICY_VERSION_MINIMUM=3.5 bash scripts/build.bash` |
| 内存不足，降低并行度 | `BUILD_JOBS=1 WORKERS=1 bash scripts/build.bash` |

### 2. 每个终端加载环境

以下示例在同一台上位机运行。**终端 A** 保持启动程序运行，**终端 B** 检查状态、保存地图或下发任务。需要持续监看或录包时另开 **终端 C**。每个终端先执行一次以下命令。

```bash
cd ~/NavigationCar_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
```

`143` 是示例域号。若已被占用，所有终端改用同一个空闲域号。单机模式下 RViz 也需在这台上位机运行。仅通过 SSH 操作时，在启动命令末尾加 `rviz:=false`。

### 3. 准备本机配置

在终端 A 执行一次。`cp -n` 会保留已有配置。启动程序自动读取工作区的 `.local/mid360.json` 和 `.local/vehicle.yaml`，缺少其中一份时，仅对该项使用包内模板。

```bash
mkdir -p .local
cp -n src/perception/sensors/config/mid360.json .local/mid360.json
cp -n src/bringup/config/vehicle.yaml .local/vehicle.yaml
ip -br -4 address
```

| 本机文件 | 启动前核对 |
|---|---|
| [mid360.json 模板](src/perception/sensors/config/mid360.json) | 在 `.local/mid360.json` 中将 `MID360.host_net_info` 的各个 IP 设为有线网口地址，将 `lidar_configs[0].ip` 设为雷达地址。模板中的 `192.168.1.50`、`192.168.1.116` 是示例，驱动外参保持零 |
| [vehicle.yaml 模板](src/bringup/config/vehicle.yaml) | 在 `.local/vehicle.yaml` 中填写运动中心离地高度 `base_height`、车体外廓半长和半宽、雷达光心相对运动中心的 `lidar_xyz` 和 `lidar_rpy`。联调前保持 `calibrated: false` |

启动日志会显示实际使用的配置路径。临时切换文件可以在命令末尾加 `lidar:=路径` 或 `vehicle:=路径`。命令行参数优先，修改本机配置后重启即可，无需重新编译。

车头在 1、2 号轮之间，左前、右前、右后、左后依次为 1、2、3、4 号轮。车体系 X 向前、Y 向左、Z 向上。平移用米，角度用弧度。

- 车体外廓为 50 cm × 50 cm，`half_length` 和 `half_width` 均为 0.25 m。轮心距由下位机单独配置。
- 雷达水平居中，X 向前、Z 向上。光心离地 0.40 m，模板暂按运动中心离地 0.12 m、光心相对运动中心高 0.28 m 设置。若实测运动中心高度不同，同时调整两项，保持 `base_height + lidar_xyz[2] = 0.40`。
- 启动时由雷达位姿和 `lidar_in_imu` 推算内置 IMU 的位姿。

**从旧版升级**　`ObstacleStatus` 新增了近场时间戳和短时恢复标志。先停止旧节点，整套运行 `bash scripts/build.bash` 并在新终端加载环境。已有的 `.local/vehicle.yaml` 会覆盖模板，核对以下字段并保留本机其他标定。旧文件缺少键盘限速项时，仍沿用对应的导航上限。

```yaml
base_height: 0.12
lidar_xyz: [0.0, 0.0, 0.28]
keyboard_max_speed: 0.80
keyboard_max_yaw_rate: 1.50
max_speed: 0.80
max_yaw_rate: 1.50
corner_speed: 0.64
```

以上为上位机指令上限。仓库中的 [C 板配置](NavigationCar/Config/chassis_config.h)对键盘和导航共用限幅，已同步为 X、Y 各轴 0.80 m/s，角速度 1.50 rad/s（单轮转速仍受 `NAV_MAX_RPM` 2000 RPM 限制）。实车以实际烧录的固件为准。

<a id="mapping"></a>

## 三、手推建图与保存

### 1. 终端 A 启动建图

将整车放在平整地面，启动时保持静止。`site` 指定**尚不存在**的输出目录。示例以 `maps/site_01` 为首次建图结果，后续先验导航复用它。

```bash
ros2 launch bringup navigation.launch.py mode:=mapping site:=maps/site_01
```

### 2. 终端 B 检查传感器

```bash
ros2 topic echo /sensors/imu/data --once --qos-reliability best_effort
ros2 topic echo /odometry/status --once
ros2 topic echo /perception/obstacle_status --once
```

| 检查对象 | 正常表现 |
|---|---|
| MID-360 | `ros2 topic hz /sensors/lidar/points` 约 10 Hz，`ros2 topic hz /sensors/imu/data` 约 200 Hz。逐条运行，按 Ctrl+C 结束测频 |
| 内置 IMU | 静止时加速度模长约 9.81 m/s²，角速度接近零 |
| DALIO | `state: 1` 表示 `TRACKING`，初始化后 `dropped_frames` 不持续增长 |
| 障碍物 | `valid: true` 持续稳定。去掉 `--once` 可连续观察，失效时查看 `reason` |

### 3. 采集并保存

确认底盘可自由滚动后，缓慢手推绕场一周并回到起点。在 RViz 查看 `/mapping/global_map` 三维点云和 `/map` 二维栅格，灰色区域为未知区域。使用电机采图时先完成 [USB 联调](#usb)，再按[键盘控制](#keyboard)操作。

停稳后在终端 B 保存，看到 `success=True` 后再到终端 A 按 Ctrl+C 退出。

```bash
ros2 service call /mapping/save std_srvs/srv/Trigger '{}'
```

每轮只保存一次。未手动保存时，正常退出会尝试保存已有有效地图。地图目录包含 `global_map.pcd`、`map.pgm`、`map.yaml`、`metadata.yaml` 及优化前后的关键帧轨迹。

<a id="navigation"></a>

## 四、导航与路线

### 1. 终端 A 选择一种模式

先关闭上一轮启动程序。下列命令均关闭 USB，可观察规划与速度话题。指定 `route` 只会加载路线文件路径，需另行[启动任务](#task)。用 RViz 指定目标时可省略 `route`。

<a id="prior"></a>

**先验地图导航（`prior`）**　适合已有地图的场地。核对 `.local/vehicle.yaml` 的 `initial_pose`（x、y、z、yaw），也可用 RViz 的 **2D Pose Estimate** 修正起点。

```bash
ros2 launch bringup navigation.launch.py mode:=prior site:=maps/site_01 route:=routes/prior.yaml
```

在终端 B 确认 `state: 1`（`CONFIRMED`）后再下发目标。

```bash
ros2 topic echo /localization/status --once
```

<a id="odom"></a>

**起点相对导航（`odom`）**　无需地图。接收任务时固定一次车体位置和朝向。[矩形示例](routes/rectangle.yaml)从起点向前 2 m、向左 1.5 m，再沿另外两条边回到起点。

```bash
ros2 launch bringup navigation.launch.py mode:=odom route:=routes/rectangle.yaml
```

<a id="slam"></a>

**在线 SLAM 导航（`slam`）**　边建图边导航。指定新的地图目录，结束时按[建图流程](#mapping)保存。

```bash
ros2 launch bringup navigation.launch.py mode:=slam site:=maps/site_02 route:=routes/slam.yaml
```

<a id="task"></a>

### 2. 下发目标与取消任务

先确认里程计、障碍观测和全局代价地图已就绪。实车还需完成[授权](#usb)。两种目标输入方式任选其一。

- **RViz 单目标**　使用 **2D Goal Pose** 拖出目标位置和朝向，松开后直接提交。目标使用 RViz 固定坐标系，`prior`、`slam` 使用 `map`，`odom` 使用 `odom`。
- **YAML 路线**　在终端 B 执行下方命令。每次调用都会重新读取指定的 YAML。服务返回成功表示已接收任务，完成情况以 `/mission/status` 为准。

```bash
ros2 service call /mission/start std_srvs/srv/Trigger '{}'
```

**终端 C 持续观察进度**，按 Ctrl+C 只会退出监看。

```bash
ros2 topic echo /mission/status --qos-durability transient_local
```

**终端 B 取消任务**。切换目标前先取消当前任务，确认车辆停稳。

```bash
ros2 service call /mission/cancel std_srvs/srv/Trigger '{}'
```

### 3. 编辑预设路线

参考 [prior.yaml](routes/prior.yaml)、[rectangle.yaml](routes/rectangle.yaml) 和 [slam.yaml](routes/slam.yaml)。示例坐标需在现场核对。`mode` 必须与启动模式一致，只有 `odom` 的 YAML 路点使用任务起点坐标。

```yaml
mode: odom
waypoints:
  - {x: 2.0, y: 0.0, type: pass}
  - {x: 2.0, y: 1.5, yaw: 1.57, type: stop}
```

- `pass` 表示途经点。进入 0.20 m 半径后切换到下一点，允许连续通过。
- `stop` 表示停车点。位置误差不超过 0.10 m、朝向误差不超过 5°，并持续停稳 0.25 s。省略 `yaw` 时按 0 rad 处理。末点必须为 `stop`。

RViz 中青色为参考路线，黄色为当前跟踪路径，绿色为实际轨迹。矩形等闭合路线先跟踪前面的必经点，再下发返回起点的路段，避免 Nav2 在起点就判定到达。前方受阻时先停车等待，持续受阻则尝试绕行并回到路线，保留必经点。无先验地图时按已观测范围分段推进。连续 15 s 无进展将结束任务。避障依据当前观测，不预测障碍物未来轨迹。

<a id="keyboard"></a>

## 五、键盘控制

### 1. 真机键盘测试（无需地图）

以下命令适用于车载机 `~/MHD-Car_ws`。先完成 [USB 联调](#usb)，退出单独运行的 USB 桥，确认 `.local/vehicle.yaml` 中 `calibrated: true`，按实际端口替换 `/dev/ttyACM0`。当前台架固件没有实体急停输入，首次测试请架空车轮并准备独立断电措施。

**终端 A** 启动雷达、里程计、避障和 USB 桥。使用 `odom` 模式，无需加载地图或路线。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch bringup navigation.launch.py mode:=odom port:=/dev/ttyACM0 rviz:=false
```

**终端 B** 启动键盘。在弹出的控制窗口按回车申请控制，等到“键盘已就绪”后再操作。没有桌面时在终端内操作。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 run mission keyboard
```

四种模式都支持键盘，同一 ROS 域只运行一个键盘程序。仅调试按键时，在终端 A 的命令中省略 `port:=/dev/ttyACM0`。显示“USB 已关闭”时只输出 ROS 速度。

- **桌面连续控制**　窗口使用 PyQt5。按住运动键时每 40 ms 发送一次。可同时按一个平移键和一个旋转键，松开哪个键就停止对应动作。按空格、切换窗口或关闭窗口立即请求零速。重新聚焦后需重新按键。
- **SSH 终端点动**　无桌面时自动启用。也可以运行 `ros2 run mission keyboard --terminal`。普通终端收不到松键事件，约 100 ms 没有新输入就发零速，系统按键连发过慢时会断续。

**终端 C（可选）** 按[环境配置](#setup)加载同一 ROS 域，检查底盘授权、里程计和近场观测。未指定串口时跳过第一条命令。

```bash
ros2 topic echo /chassis/status --once
ros2 topic echo /odometry/status --once
ros2 topic echo /perception/obstacle_status --once
```

连接底盘时，零速握手完成后 `ready` 应为 `true`。里程计须处于 `TRACKING`。可分别用 `ros2 topic echo /teleop/velocity` 和 `ros2 topic echo /cmd_vel` 对照按键输入和保护后的输出。

### 2. 近场限速与暂停

在室内平地，光心高 0.40 m、水平安装时，按 [MID-360 下视角](https://www.livoxtech.com/cn/mid-360/specs) 7° 计算，最近地面约在 `0.40 / tan(7°) ≈ 3.26 m`。实时过滤和建图都按标定高度、DALIO 重力方向计算离地高度。地面点数只用于诊断，缺少地面回波不会撤销控制。

近场半径 1.40 m，按离地 0.06～1.20 m 过滤每个回波。高物体的下部仍可触发保护。系统用里程计保留已见、随后进入下视盲区的低障碍。**初始就在盲区中的低物体可能完全看不到**，已移走的物体也可能保留到重新进入视场。开车前检查低矮障碍和台阶。

- **自动导航**　全局和局部代价地图同时接收实测障碍和近场点云，盲区补点也参与绕行。仅用实测射线清障。任务层保留路段限速和受阻重规划，跳过键盘的近场限速。
- **键盘控制**　沿当前指令的直线或圆弧检查车体外接圆及贴身余量。按默认配置，预计再移动 0.15 m 以内会触碰停车圈边界时停车，0.15～0.43 m 之间随可行距离缩短而减速。侧方墙面未进入行驶范围时可沿墙行驶，前方受阻时可向空旷方向退开。原地自旋由贴身停车圈覆盖。
- **共用贴身停车**　50 cm 方形车体的规划半径和 Collision Monitor 停车半径均设为约 0.404 m。圈内单点即全向停车，包括倒车和自旋。出现 `Stop polygon` 时检查贴身障碍。

近场点云晚于状态消息到达时，当前控制周期先发零速。雷达帧与里程计短时未配对、里程计或先验定位暂时降级时，任务暂停并清除旧速度。恢复后键盘需重新按键，导航先重新规划到尚未通过的必经点。暂停持续 0.30 s 时撤权，数据超时、定位丢失或底盘故障可更早结束任务。重新申请控制前先处理 `/mission/status` 提示的原因。

### 3. 按键与控制权切换

| 按键 | 动作 |
|---|---|
| 回车 | 申请键盘控制，等待“键盘已就绪” |
| `W` / `S` | 前进 / 后退 |
| `A` / `D` | 左移 / 右移 |
| `Q` / `E` | 左前 / 右前 |
| `Z` / `C` | 左后 / 右后 |
| `J` / `K` | 逆时针 / 顺时针自旋 |
| 空格 | 零速等待，保留键盘控制 |
| `Esc` 或 `Ctrl+C` | 退出键盘并释放控制 |

使用英文输入法，字母不区分大小写，无需按 Shift。**`Q` 现在是左前斜移，退出请用 `Esc` 或 `Ctrl+C`。** 桌面窗口可按住 `W` + `J` 前进并逆时针旋转，终端点动一次只处理一个键。任务节点只采用 150 ms 内的指令，键盘心跳中断超过 250 ms 结束控制。已就绪后无需重复按回车。

键盘平移目标为 **0.80 m/s**，斜移时两轴各约 0.566 m/s。自旋目标为 **1.50 rad/s**（约 86°/s），边走边转时同时请求这两项速度。按旧遥控器满杆 3000 RPM、减速比 19、轮半径 7.5 cm 和轮心到车心 20 cm 估算，满杆自旋约 6.20 rad/s，当前键盘自旋相当于约 24% 满杆。

整车启动时，`.local/vehicle.yaml` 中的 `keyboard_max_speed`、`keyboard_max_yaw_rate` 分别限制键盘平移和自旋，模板值为 0.80 和 1.50。旧配置缺少某项时沿用对应的导航上限。实际输出还受近场防撞和下位机限幅约束。更换固件后先架空核对轮向、限流和松键停车，再在隔离场地验证制动距离。

导航中首次按回车只取消导航。确认停车后再按回车申请键盘。切回导航时先退出键盘，再下发目标。连接实车时，两种切换都要等 C 板重新分配授权号。

<a id="usb"></a>

## 六、USB 联调与实车运行

### 1. 单独检查 C 板通信

**当前源码采用台架软件使能，未接入实体使能和急停 GPIO。** 请先按[硬件联调清单](NavigationCar/Docs/commissioning.md)确认实际烧录版本、架空车轮并准备独立断电措施。做无输出检查时使用锁定固件。以下命令单独启动 USB 桥，确保同一 ROS 域没有其他任务或速度发布者，按实际端口替换示例路径。

```bash
ls -l /dev/serial/by-id/
```

**终端 A** 启动通信桥。

```bash
ros2 run usb_bridge usb_bridge --ros-args -p port:=/dev/ttyACM0
```

**终端 B** 查看状态，检查完按 Ctrl+C 退出监看。

```bash
ros2 topic echo /chassis/status
```

| 固件配置 | 授权条件与预期状态 |
|---|---|
| 锁定检查，`NAV_COMMISSIONED=0` | `grant=0`，`fault.bit0=1`，无法使能 |
| 台架，当前源码 | USB、CAN 和四轮反馈等就绪满 200 ms 后自动发号。此时 `mode=2`、`grant≠0`、`motors=15`、`fault=0`、`flags=0`、`ready=false`，等待新任务 |
| 实体使能，需配置输入 | 底盘就绪并确认急停回路正常后，关闭再打开实体使能才发号 |

两种使能方式共用 [USB V1 协议](docs/usb_protocol.md)。不需要遥控器。仅启动通信桥不会申请运动控制。握手成功时 `flags=2`，`ack` 对应本轮已发序号，`ready=true`。

### 2. 整车运行

**启动前**　先退出单独运行的 USB 桥。验证实体使能和独立急停，架空核对轮序、极性、减速比与限流。按[USB V1 协议](docs/usb_protocol.md)完成双方联调，核对车体标定和限速后再将本机车辆配置的 `calibrated` 设为 `true`。

**终端 A 启动整车**　在隔离场地安排专人负责急停，保持实体使能关闭。整车启动程序仅在 `input:=live`、`use_sim_time:=false`、车辆已标定且指定端口时打开串口。

```bash
ros2 launch bringup navigation.launch.py mode:=prior site:=maps/site_01 \
  route:=routes/prior.yaml port:=/dev/ttyACM0
```

**终端 B 确认授权**　确认定位和近场观测正常，按上表检查 `/chassis/status` 的授权状态，再[启动任务](#task)。电动建图则在[建图命令](#mapping)末尾追加相同的 `port` 参数并使用键盘。

USB 桥先发零速使能帧，收到对应 `ack` 且 `flags.bit1=1` 后才允许非零速度。若握手和释放帧全部丢失，桥只对仍未使能的旧号补发零速释放帧。任务结束、故障或断联后，等新授权号出现，再按回车或发起新导航任务。旧任务不会自动恢复。

桥按 20 Hz 发令，状态或确认连续 200 ms 无进展时撤权。C 板独立检查 200 ms 指令超时。固件通过电机反馈判断掉线，未直接监测动力电压。联调时需单独验证 USB 持续供电下的动力断开与恢复。紧急情况使用硬件急停，避免直接向 `/cmd_vel` 发速度。

<a id="recording"></a>

## 七、录包、回放与成绩统计

### 1. 终端 C 录包

启动整车节点后执行，按 Ctrl+C 结束录制。每次使用新目录。

```bash
mkdir -p output/bags
ros2 bag record -o output/bags/run_01 /livox/lidar /livox/imu /odom /tf /tf_static \
  /odometry/status /localization/status /perception/obstacle_status \
  /mission/reference /mission/path /mission/actual /mission/status /cmd_vel /chassis/status
```

### 2. 离线回放原始数据并重新建图

先退出实车节点和 USB 桥。两个终端加载相同环境并使用独立的回放域。只回放原始点云与 IMU，让上位机重新计算里程计和地图。

**终端 A** 启动离线建图，等待录包时钟。

```bash
export ROS_DOMAIN_ID=144
ros2 launch bringup navigation.launch.py mode:=mapping input:=raw use_sim_time:=true \
  site:=maps/replay_01 rviz:=false
```

**终端 B** 播放指定的话题。回放结束后，按[建图流程](#mapping)保存地图。

```bash
export ROS_DOMAIN_ID=144
ros2 bag play output/bags/run_01 --clock 100 --topics /livox/lidar /livox/imu
```

### 3. 汇总导航记录

每次导航自动写入 `output/runs/`。只对同一场地、路线和参数的记录做比较。可在导航启动命令末尾加 `runs:=output/runs/rectangle` 单独分组，再执行以下命令。

```bash
python3 scripts/results.py output/runs/rectangle/*.csv
```

[统计脚本](scripts/results.py)输出完成率、用时中位数、跟踪误差 P95、绕行最大偏离和近场最小观测净距。净距来自点云估算，`nan` 表示无近场回波，不能据此判断前方畅通。

<a id="reference"></a>

## 八、参数与排查

查看当前安装版本支持的全部启动参数，无需启动硬件。

```bash
ros2 launch bringup navigation.launch.py --show-args
```

| 启动参数 | 用途与默认值 |
|---|---|
| `mode`、`site` | 默认 `mapping` 和 `maps/site_01`。`mapping`、`slam` 写新目录，`prior` 读取已有目录，`odom` 无需地图 |
| `route`、`runs` | 路线文件默认留空，导航记录默认写入 `output/runs/`。`mapping` 不接受路线 |
| `lidar`、`vehicle` | 分别指定雷达 JSON 和车辆 YAML。命令行优先，其次是工作区 `.local/`，最后是[包内模板](#setup) |
| `rviz`、`use_sim_time` | 默认打开 RViz 并用系统时钟。无图形界面加 `rviz:=false`，录包回放加 `use_sim_time:=true` |
| `port` | 默认留空。启用实体底盘前先完成 [USB 联调](#usb) |

| `input` 取值 | 数据来源 |
|---|---|
| `live`（默认） | 连接 MID-360，启动程序加载驱动、适配器和 DALIO |
| `raw` | `/livox/lidar` 和 `/livox/imu`，适合独立驱动或原始录包 |
| `sensors` | 适配后的 `/sensors/lidar/points` 和 `/sensors/imu/data` |
| `processed` | 建图使用同刻的 `/odom` 和 `/odometry/cloud_body`。键盘与导航还需对应 TF、里程计状态和适配后的雷达点云 |

| 现象或调整目标 | 优先检查 |
|---|---|
| 雷达没有数据 | 对照 `ip -br -4 address` 与 `.local/mid360.json`。确认有线网卡和雷达在同一网段，重启后复查临时网卡地址 |
| 里程计未进入 `TRACKING` | 静止启动，检查点云、IMU 的频率和时间戳。使用 [DALIO 参数](src/perception/dalio/config/mid360.yaml)核对输入话题和时间偏移 |
| 近场减速或停车 | 查看 `/mission/status` 和 `ros2 topic echo /diagnostics/cloud_filter --once`。`near_measured` 为当帧近点，`near_projected` 为历史补点，`ground_samples` 为地面诊断计数。在 RViz 查看 `/perception/near_obstacles` |
| 先验定位未确认 | 检查地图是否匹配场地，用 RViz 重设初始位姿，查看 [配准参数](src/perception/localization/config/localization.yaml) |
| 路线未执行 | 读取 `/mission/start` 的返回消息和 `/mission/status`。确认路线模式、[任务条件](src/navigation/mission/mission.py)、传感器状态和 USB 授权 |
| 调整速度与避障 | `.local/vehicle.yaml` 中自主导航默认平移上限 0.80 m/s、转弯 0.64 m/s、角速度上限 1.50 rad/s。[键盘控制](#keyboard)单独限速。核对 [Nav2 配置](src/navigation/nav2_config/config/nav2.yaml)和[底盘限幅](NavigationCar/Config/chassis_config.h)，实测各方向制动距离、延迟和盲区后再提速 |
