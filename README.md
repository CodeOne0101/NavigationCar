# 全向小车自主导航

**车载机** `columbina` 在 `~/MHD-Car_ws` 运行 ROS 2 Humble。**本机**用 VS Code Remote-SSH 打开这个目录，用 Foxglove 看地图、发目标。

| 现在要做什么 | 终端 A | 终端 B | 终端 C |
|---|---|---|---|
| [只用键盘开车](#keyboard) | `odom`，无需地图 | 键盘遥控 | 无需开启 |
| [采集并保存新地图](#mapping) | `mapping`，写入新目录 | 键盘采图，退出后保存 | 可选，查看实时地图 |
| [在已有地图上点选目标](#prior) | `prior`，读取已保存的地图 | 检查定位、取消任务 | Foxglove 桥接 |
| [按 YAML 跑路线](#navigation) | [已有地图](#route-prior)、[起点相对](#odom) 或 [在线建图](#slam) | 启动、查看、取消任务 | 可选，查看路线 |

[首次部署](#setup) · [USB 联调](#usb) · [Foxglove 连接](#foxglove) · [录包与回放](#recording) · [故障排查](#troubleshooting) · [参数速查](#reference) · [项目结构](#architecture)

**选一行任务，按列开终端。** A、B、C 都在 VS Code 远程窗口中新建。使用普通终端时，每个终端先执行 `ssh columbina`。各流程的第一个命令块已包含目录和环境设置，同一终端的后续步骤可直接接着执行。

- **实车运行**　键盘、键盘建图和导航命令已带 `port:=/dev/ttyACM0`。按实际设备替换端口，启动后看 A 的第一条模式日志，应显示 `USB /dev/ttyACM0`。若显示 `USB 关闭`，即使 Foxglove 画出了路径，整车程序也不会向底盘发送速度。
- **切换模式**　先退出键盘或取消任务，确认停车后在 A 按 `Ctrl+C`。同一时间只运行一套整车启动程序，C 中的 Foxglove 桥可继续使用。
- **首次使用电机**　先完成 [USB 联调](#usb)。仓库内的台架固件采用软件使能，未接入实体急停输入。首次联调请架空车轮并准备独立断电措施。

<details>
<summary>只看数据或试规划，关闭底盘输出</summary>

从 A 的启动命令中删去 `port:=/dev/ttyACM0`，确认日志显示 `USB 关闭`，跳过 B 的 `/chassis/status` 检查。此时仍会发布 `/cmd_vel`，请确认没有其他底盘程序接收该话题。车辆静止时，导航可能在 15 秒后报告无进展。

</details>

<a id="keyboard"></a>

## 1. 键盘遥控

**两个车载机终端。** 无需地图。已在建图或导航时，保留原来的 A，只执行下面的 B。键盘遥控由操作者判断障碍和制动距离，靠近障碍物时不会自动停车。

### A · 启动底盘和里程计

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch bringup navigation.launch.py mode:=odom port:=/dev/ttyACM0 rviz:=false
```

### B · 申请控制并驾驶

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 run mission keyboard --terminal
```

按一次回车，等到 **键盘已就绪** 后再操作。使用英文输入法，字母不区分大小写。每个 ROS 域只开一个键盘程序。

| 按键 | 动作 |
|---|---|
| `W` / `S` | 前进 / 后退 |
| `A` / `D` | 左移 / 右移 |
| `Q` / `E` | 左前 / 右前 |
| `Z` / `C` | 左后 / 右后 |
| `J` / `K` | 逆时针 / 顺时针自旋 |
| 空格 | 停车，保留控制权 |
| `Esc` 或 `Ctrl+C` | 退出键盘，释放控制权 |

看到 **终端连续控制** 时，长按持续移动，松开停止对应动作。可以同时按 `W` 和 `J`。若显示 **终端点动模式**，长按可能先动一下再停顿。请在本机 VS Code 用户设置中启用 [`terminal.integrated.enableKittyKeyboardProtocol`](https://code.visualstudio.com/updates/v1_109#_new-vt-features)，新建终端再运行 B。

**切换控制权**　导航中第一次按回车只取消导航。停稳并等 C 板重新授权后，再按回车接管。切回自动导航时先按 `Esc`，等新授权号后再发目标。

<details>
<summary>桌面窗口、按键刷新和速度限制</summary>

- 有图形桌面时，省略 `--terminal` 可打开 PyQt5 控制窗口。无桌面时自动使用终端。
- 连续控制每 40 ms 发送一次。松键、按空格或失焦时更新速度，终端运动中约 250 ms 无响应会清除按键。点动模式约 100 ms 无新输入就归零，一次只处理一个键。
- 任务节点只采用 150 ms 内的指令，键盘心跳中断超过 250 ms 时结束控制。可对照 `/teleop/velocity` 和 `/cmd_vel` 查看输入和限速后的输出。
- 键盘请求平移 0.80 m/s、旋转 1.50 rad/s，斜移每轴约 0.566 m/s。最终速度还受[车载机和固件限幅](#limits)约束。

</details>

<a id="mapping"></a>

## 2. 建图与保存

**键盘建图用 A、B 两个终端。** 命令按启动时间生成新地图目录，保留已有地图。无需提前创建目录。启动时让小车在平地上保持静止。

### A · 启动建图

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch bringup navigation.launch.py mode:=mapping port:=/dev/ttyACM0 site:="maps/site_$(date +%Y%m%d_%H%M%S)" rviz:=false
```

想边走边看图，可在 [C 启动 Foxglove 桥](#foxglove)，打开 `/map` 或 `/mapping/global_map`。

<details>
<summary>手推建图时，用这组命令替换 A，关闭 USB</summary>

确认车轮能自由滚动。B 检查完里程计后直接手推采图，跳过键盘命令。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch bringup navigation.launch.py mode:=mapping site:="maps/site_$(date +%Y%m%d_%H%M%S)" rviz:=false
```

</details>

### B · 检查里程计，再开始采图

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 topic echo /odometry/status --once
```

确认 `state: 1` 后，在同一终端启动键盘。按回车，等待“键盘已就绪”。缓慢绕场一周，覆盖各条通道并回到起点。

```bash
ros2 run mission keyboard --terminal
```

### B · 停稳、退出键盘、保存地图

按空格停车，再按 `Esc` 回到命令行。**保持 A 运行**，在 B 执行保存命令。

```bash
ros2 service call /mapping/save std_srvs/srv/Trigger '{}'
```

看到 `success=True` 后，记下 `message` 返回的地图目录，再到 A 按 `Ctrl+C`。每轮只保存一次。未手动保存时，正常退出会尝试保存已有的有效地图。

| 新地图目录中的文件 | 用途 |
|---|---|
| `map.yaml`、`map.pgm` | 二维栅格和地图参数，供全局规划使用 |
| `global_map.pcd` | 三维点云，供先验定位使用 |
| `odometry_poses.txt`、`optimized_poses.txt` | 优化前后的关键帧轨迹 |
| `metadata.yaml` | 建图参数、配对和回环统计 |

<a id="prior"></a>

## 3. Foxglove 点选目标，实车导航

**车载机开 A、B、C，本机打开 Foxglove。** 以下使用已录好的 `maps/site_01`。要使用上一节的新图，把 A 中 `site:=` 后的路径换成保存时返回的目录。单目标导航不需要 `route` 或 `/mission/start`。

### A · 加载已有地图，连接底盘

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch bringup navigation.launch.py mode:=prior site:=maps/site_01 port:=/dev/ttyACM0 rviz:=false
```

确认 A 显示 `模式 prior，输入 live，USB /dev/ttyACM0`。保持 A 运行，先在 B 检查底盘和定位，再在 Foxglove 点选目标。

### B · 检查底盘、定位和任务状态

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
timeout 5s ros2 topic echo /chassis/status --once
ros2 topic echo /localization/status --once
ros2 topic echo /perception/obstacle_status --once
ros2 topic echo /mission/status --qos-durability transient_local --once
```

- **底盘**　等待任务时应有 `mode: 2`、非零 `grant`、`motors: 15`、`fault: 0`。此时 `ready: false` 正常，任务开始并完成零速握手后才变为 `true`。5 秒内没有底盘消息时，先查 [USB 连接](#troubleshooting)。
- **定位与感知**　定位应为 `state: 1`，障碍观测应为 `valid: true`。若定位尚未确认，先连上 Foxglove 修正初始位姿，再复查。

<a id="foxglove"></a>

### C · 启动 Foxglove 桥

已运行的桥可复用。首次使用若缺少包，在车载机执行 `sudo apt install ros-humble-foxglove-bridge`。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch foxglove_bridge foxglove_bridge_launch.xml address:=127.0.0.1 \
  'capabilities:=[clientPublish,connectionGraph]' \
  'client_topic_whitelist:=[/initialpose,/goal_pose]'
```

桥只监听车载机回环地址，客户端只允许发布初始位姿和导航目标。保持 C 运行。

### 本机 · 首次连接与布局设置

1. 在 VS Code 远程窗口的[端口面板](https://code.visualstudio.com/docs/remote/ssh#_forwarding-a-port-creating-ssh-tunnel)转发 `8765`。本机 Foxglove 选择 **Foxglove WebSocket**，连接 `ws://127.0.0.1:8765`。如果 VS Code 分配了其他本地端口，按面板显示的端口连接。
2. 添加 **3D 面板**，固定参考系和显示参考系都选 `map`。点击右侧 **3D** 切换为二维俯视。
3. 在面板设置的 **发布** 中，将 **二维位姿（2D Pose）** 设为 `/goal_pose`，**二维位姿估计（2D Pose Estimate）** 设为 `/initialpose`。保存布局后可以复用。

| 想看什么 | 在面板的「主题」中开启 |
|---|---|
| 原始地图与车体轮廓 | `/map`、`/local_costmap/published_footprint` |
| 目标、规划路径、实际轨迹 | `/goal_pose`、`/mission/path`、`/mission/actual` |
| 参考路线和路点 | `/mission/reference`、`/mission/waypoints` |
| 实时障碍与规划代价 | 按需开启 `/perception/obstacles`、`/global_costmap/costmap`、`/local_costmap/costmap` |

只看原图时，关闭两张 `costmap` 的显示。检查移走的障碍是否还影响规划时，单独显示 `/global_costmap/costmap`，再打开 `/perception/obstacles` 和 `/perception/near_obstacles` 核对当前观测。`/map` 上可能仍有旧障碍。隐藏图层不影响导航避障。

### 本机 · 点选目标

在 [Foxglove 右侧工具栏](https://docs.foxglove.dev/docs/visualization/panels/3d#publish)右键或长按尺子下方的靶心，选择对应工具。第一次点击指定位置，第二次点击指定朝向。

- **二维位姿估计**　仅在定位未确认或与现场不符时使用。标出小车当前车位和车头方向，等定位重新确认。
- **二维位姿**　定位正确后，在空闲区域标出目标位置和到达朝向。**第二次点击直接提交任务，实车可能立即起步。**

### B · 监看或取消任务

```bash
ros2 topic echo /mission/status --qos-durability transient_local
```

`Ctrl+C` 只退出监看。要中止导航或更换目标，在 B 取消任务，确认车辆停稳后再发新目标。

```bash
ros2 service call /mission/cancel std_srvs/srv/Trigger '{}'
```

<details>
<summary>改用 RViz 点选目标</summary>

保留 A 和 B。车载机有桌面时可将 A 的 `rviz:=false` 改为 `rviz:=true`。本机 Linux 桌面支持 X11 时，也可保留 `rviz:=false`，在本机新开终端执行 `ssh -X columbina`，登录后启动 RViz。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
export LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
rviz2 -d src/bringup/rviz/navigation.rviz -f map
```

用 **2D Pose Estimate** 修正起点，用 **2D Goal Pose** 拖出目标位置和朝向，松开提交。[项目视图](src/bringup/rviz/navigation.rviz)中青色为参考路线，黄色为当前路径，绿色为实际轨迹。`rviz:=false` 时先验定位节点不发布 `/localization/prior` 三维点云，二维 `/map` 仍可用。

</details>

<a id="navigation"></a>

## 4. 按 YAML 路线实车导航

**两个车载机终端。** A 的 `route` 指定文件路径，B 每次调用 `/mission/start` 时才读取路线并启动任务。先核对示例坐标与实际场地。可选用 [Foxglove](#foxglove) 查看路线。

### A · 选择一种路线模式

下面三条启动命令都已带串口参数，只运行其中一条。确认 A 显示 `USB /dev/ttyACM0` 后再执行 B。用 Foxglove 临时点选单个目标时，直接用[第 3 节](#prior)。

<a id="route-prior"></a>

**已有地图 · `prior`**　[示例路线](routes/prior.yaml)使用 `map` 坐标。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch bringup navigation.launch.py mode:=prior site:=maps/site_01 port:=/dev/ttyACM0 route:=routes/prior.yaml rviz:=false
```

<a id="odom"></a>

**起点相对导航 · `odom`**　[矩形路线](routes/rectangle.yaml)以接收任务时的车位和车头方向为基准，先前进 2 m，再左移 1.5 m，最后沿另两条边回到起点。用图形界面点选时，固定参考系和显示参考系都用 `odom`。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch bringup navigation.launch.py mode:=odom port:=/dev/ttyACM0 route:=routes/rectangle.yaml rviz:=false
```

<a id="slam"></a>

**边建图边导航 · `slam`**　[示例路线](routes/slam.yaml)使用 `map` 坐标。命令按启动时间生成新地图目录，避免与已有地图重名。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 launch bringup navigation.launch.py mode:=slam port:=/dev/ttyACM0 site:="maps/slam_$(date +%Y%m%d_%H%M%S)" route:=routes/slam.yaml rviz:=false
```

<a id="task"></a>

### B · 检查、启动、监看、取消

先确认[底盘已授权](#usb)、里程计 `state: 1`、障碍观测 `valid: true`，等全局代价地图和 Nav2 就绪。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
timeout 5s ros2 topic echo /chassis/status --once
ros2 topic echo /odometry/status --once
ros2 topic echo /perception/obstacle_status --once
```

`prior` 模式再执行 `ros2 topic echo /localization/status --once`，确认 `state: 1`。若 5 秒内没有底盘消息，先查 [USB 连接](#troubleshooting)。

**启动并监看**　调用 `/mission/start` 后实车可能立即起步。`success=True` 表示已接收任务，完成情况看 `/mission/status`。任务结束后可以修改同一份 YAML，再次调用启动服务，无需重启 A。

```bash
ros2 service call /mission/start std_srvs/srv/Trigger '{}'
ros2 topic echo /mission/status --qos-durability transient_local
```

**取消**　先按 `Ctrl+C` 退出监看，再用下方命令中止任务。停止监看不会停车。

```bash
ros2 service call /mission/cancel std_srvs/srv/Trigger '{}'
```

**仅 `slam` 保存新图**　任务结束、车辆停稳后，在 B 保存。看到 `success=True` 再退出 A。

```bash
ros2 service call /mapping/save std_srvs/srv/Trigger '{}'
```

<details>
<summary>路线格式与到达条件</summary>

`mode` 必须与启动模式一致。坐标单位为米，`yaw` 单位为弧度，省略时为 0。只有 `odom` 模式的 YAML 路点相对任务起点。

```yaml
mode: odom
waypoints:
  - {x: 2.0, y: 0.0, type: pass}
  - {x: 2.0, y: 1.5, yaw: 1.57, type: stop}
```

- `pass` 为途经点，进入 0.20 m 半径后切换到下一点，允许连续通过。
- `stop` 为停车点，要求位置误差不超过 0.10 m、朝向误差不超过 5°，持续停稳 0.25 s。末点必须为 `stop`。
- 闭合路线先跟踪必经点，再下发返回起点的路段。无先验地图时按已观测范围分段推进。连续 15 s 无进展会结束任务。

</details>

---

<a id="setup"></a>

## 5. 首次部署与更新

使用 Ubuntu 22.04、ROS 2 Humble 和 Bash。在车载机按[依赖说明](dependencies/README.md)安装系统包。已有工作区时跳过克隆。首次联调先断开下位机 USB。

### 获取与编译

仅在车载机尚无工作区时克隆。

```bash
git clone https://github.com/CodeOne0101/NavigationCar.git ~/MHD-Car_ws
```

首次构建或更新源码后，先停掉旧节点，再在车载机执行以下命令。编译完成后从上方对应场景的新终端开始运行。

```bash
cd ~/MHD-Car_ws
bash scripts/build.bash
```

[构建脚本](scripts/build.bash)在工作区内安装 Livox SDK，编译 `src/` 和 `dependencies/`。C 板固件单独编译。内存不足时改用 `BUILD_JOBS=1 WORKERS=1 bash scripts/build.bash`。CMake 4 提示 Livox SDK 旧版兼容性已移除时，改用 `CMAKE_POLICY_VERSION_MINIMUM=3.5 bash scripts/build.bash`。

### 配置雷达和车体

`cp -n` 保留已存在的标定文件。启动时优先读取命令行指定的文件，其次读取 `.local/`，缺少哪一份就对该项使用包内模板。编辑 `.local/` 后重启即可。

```bash
cd ~/MHD-Car_ws
mkdir -p .local
cp -n src/perception/sensors/config/mid360.json .local/mid360.json
cp -n src/bringup/config/vehicle.yaml .local/vehicle.yaml
ip -br -4 address
```

| 车载机配置 | 核对内容 |
|---|---|
| [`.local/mid360.json` 模板](src/perception/sensors/config/mid360.json) | `MID360.host_net_info` 里的 IP 填车载机有线网口地址，`lidar_configs[0].ip` 填雷达地址。模板中的 `192.168.1.50`、`192.168.1.116` 为示例，驱动外参保持零 |
| [`.local/vehicle.yaml` 模板](src/bringup/config/vehicle.yaml) | 核对运动中心离地高度 `base_height`、外廓半长半宽、光心相对运动中心的 `lidar_xyz` 与 `lidar_rpy`。`initial_pose` 为先验地图中的 `[x, y, z, yaw]`。联调前保持 `calibrated: false` |

车头在 1、2 号轮之间，左前、右前、右后依次为 1、2、3、4 号轮。车体系 X 向前、Y 向左、Z 向上。车体外廓 50 cm × 50 cm，半长半宽均为 0.25 m。模板按雷达水平居中、运动中心高 0.12 m、光心高 0.40 m 配置，实测时保持 `base_height + lidar_xyz[2]` 等于光心高度。启动程序由雷达位姿和 `lidar_in_imu` 推算内置 IMU 位姿。

**障碍投影高度**　`.local/vehicle.yaml` 中的 `min_height` 和 `max_height` 按离地高度设置。默认将 6～60 cm（含边界）的回波标为障碍，保留该范围内的桌腿和横梁，忽略高于 60 cm 的桌面。此范围用于实时避障和新建的二维地图，不裁剪三维定位点云。旧地图中的桌面投影不会随参数修改自动消失，要更新底图可重新建图或[回放原始数据](#recording)。

<a id="limits"></a>

<details>
<summary>升级旧配置与限速</summary>

升级时保留车载机已有标定，核对以下字段。旧文件没有键盘限速项时，沿用对应的导航上限。重启后用 `ros2 topic info /cmd_vel --verbose` 确认只有 `mission` 在发布。

```yaml
base_height: 0.12
lidar_xyz: [0.0, 0.0, 0.28]
min_height: 0.06
max_height: 0.60
keyboard_max_speed: 0.80
keyboard_max_yaw_rate: 1.50
max_speed: 0.80
max_yaw_rate: 1.50
corner_speed: 0.64
planning_margin: 0.02
inflation_radius: 0.60
```

规划参数单位为米。用上面两项替换旧的 `stop_margin`、`slow_margin` 或 `inflation_margin`，保留车辆标定和限速。修改 `.local/vehicle.yaml` 后重新启动导航。

仓库中的 [C 板配置](NavigationCar/Config/chassis_config.h)对键盘和导航共用限幅，X、Y 各轴为 0.80 m/s，角速度为 1.50 rad/s。单轮转速上限 `NAV_MAX_RPM` 为 2000 RPM。实车以实际烧录的固件为准。

</details>

<a id="usb"></a>

## 6. USB 联调与授权

先看[硬件联调清单](NavigationCar/Docs/commissioning.md)和 [USB V1 协议](docs/usb_protocol.md)。**单独检查通信时先退出整车启动程序**，同一 ROS 域内不要运行其他任务或速度发布者。架空车轮并准备独立断电措施，做无输出检查时使用锁定固件。

**A · 检查设备，按实际端口启动独立 USB 桥**

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ls -l /dev/serial/by-id/
ros2 run usb_bridge usb_bridge --ros-args -p port:=/dev/ttyACM0
```

**B · 查看底盘状态**

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
ros2 topic echo /chassis/status
```

| 阶段 | 预期状态 |
|---|---|
| 锁定固件 `NAV_COMMISSIONED=0` | `grant=0`、`fault.bit0=1`，无法使能 |
| 台架软件使能，等待任务 | USB、CAN 和四轮反馈等就绪满 200 ms 后自动发号。`mode=2`、`grant≠0`、`motors=15`、`fault=0`、`flags=0`、`ready=false` |
| 配置了实体使能输入的固件 | 底盘就绪且急停回路正常后，关闭再打开实体使能才发号 |
| 整车任务完成零速握手 | `flags=2`、`ack` 对应本轮零速使能帧、`ready=true`，允许非零速度 |

单独启动 USB 桥不会申请控制。检查完在 B、A 依次按 `Ctrl+C`，**退出独立 USB 桥**。核对轮序、极性、减速比、限流和车体标定，验证急停和断电措施。完成联调后将 `.local/vehicle.yaml` 的 `calibrated` 设为 `true`，在隔离场地按上方场景启动整车。

任务结束、故障或断联后，等待新的 `grant` 再申请控制。桥按 20 Hz 发令，状态或确认连续 200 ms 无进展时撤权，C 板独立检查 200 ms 指令超时。固件通过电机反馈判断掉线，需单独验证 USB 供电期间动力断开和恢复的行为。紧急情况使用独立急停或断电措施。

<a id="recording"></a>

## 7. 录包、回放与统计

### 录制原始数据和任务话题

保持整车程序运行，另开一个车载机终端。录制目录必须是新目录，按 `Ctrl+C` 结束。保存地图和录制 rosbag 独立进行。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
mkdir -p output/bags
ros2 bag record -o output/bags/run_01 /livox/lidar /livox/imu /odom /tf /tf_static \
  /odometry/status /localization/status /perception/obstacle_status \
  /mission/reference /mission/path /mission/actual /mission/status /cmd_vel /chassis/status
```

### 回放并重新建图

先退出实车节点和 USB 桥。回放的两个终端都用独立域 `144`，只播放原始点云和 IMU，重新计算里程计和地图。

**A · 等待录包时钟**

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=144
ros2 launch bringup navigation.launch.py mode:=mapping site:=maps/replay_01 \
  input:=raw use_sim_time:=true rviz:=false
```

**B · 播放数据**

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=144
ros2 bag play output/bags/run_01 --clock 100 --topics /livox/lidar /livox/imu
```

**B · 回放结束后保存地图**　确认 `success=True` 后退出 A。

```bash
ros2 service call /mapping/save std_srvs/srv/Trigger '{}'
```

### 统计导航记录

每次导航自动写入 `output/runs/`。只比较同一场地、路线和参数的记录。例如在启动命令末尾加 `runs:=output/runs/rectangle` 单独分组，完成多轮后执行以下命令。

```bash
cd ~/MHD-Car_ws
python3 scripts/results.py output/runs/rectangle/*.csv
```

[统计脚本](scripts/results.py)输出完成率、用时中位数、跟踪误差 P95、绕行最大偏离和近场最小观测净距。净距来自点云估算，`nan` 表示无近场回波，不能据此判断前方畅通。

<a id="troubleshooting"></a>

## 8. 故障排查

在新的车载机终端先加载环境，再按现象选择检查项。持续监看的命令按 `Ctrl+C` 退出。

```bash
cd ~/MHD-Car_ws
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=143
```

| 现象 | 优先检查 |
|---|---|
| 看不到节点、服务一直等待 | 所有实车终端都在车载机执行，`ROS_LOCALHOST_ONLY=1`，`ROS_DOMAIN_ID=143`。若域号冲突，所有相关进程一起换到同一空闲域并重启 |
| 雷达没有数据 | 对照 `ip -br -4 address` 与 `.local/mid360.json`，确认有线网卡和雷达在同一网段。用 `ros2 topic hz /sensors/lidar/points` 和 `ros2 topic hz /sensors/imu/data` 分别检查约 10 Hz 和 200 Hz |
| 里程计没有进入 `TRACKING` | 保持静止，用 `ros2 topic echo /odometry/status` 检查 `dropped_frames` 是否持续增长。用 `ros2 topic echo /sensors/imu/data --once --qos-reliability best_effort` 检查静止时加速度模长约 9.81 m/s²、角速度接近零，核对 [DALIO 参数](src/perception/dalio/config/mid360.yaml) |
| 地图目录已存在 | `mapping`、`slam` 要新目录。使用已有地图时选 `prior`，保留原始地图 |
| Foxglove 连不上或图层不对 | 检查 C、VS Code 转发的本地端口和 ROS 域。显示原图选 `/map`，关闭两个代价地图图层。目标话题用 `/goal_pose`，选择二维位姿工具 |
| 先验定位未确认 | 检查场地、`initial_pose` 和[配准参数](src/perception/localization/config/localization.yaml)。用 `/initialpose` 修正车位，等 `/localization/status` 恢复 `state: 1` |
| 目标没反应或路线未执行 | 查看 A 的拒绝原因和 `/mission/status`。确认已退出键盘、上一任务已结束、坐标系正确。YAML 还要检查 `mode` 和 `/mission/start` 返回值 |
| 目标被占用或未找到可行路径 | 在全局代价地图检查目标周围和通道宽度。障碍移走后，雷达需要连续观测到原位置已空。等待期间任务会自动重试，连续 15 秒无进展结束后需重新下发目标 |
| Foxglove 有路径，车不动，A 显示 `USB 关闭` | 取消任务并确认停稳，在 A 按 `Ctrl+C`。重新运行带 `port:=/dev/ttyACM0` 的[点选导航](#prior)或 [YAML 路线](#navigation)命令。确认底盘授权后重新提交目标 |
| A 显示了串口，车仍不动 | 用 `ls -l /dev/serial/by-id/` 核对设备指向的端口。用 `timeout 5s ros2 topic echo /chassis/status --once` 检查[授权与握手](#usb)。若无消息，查看 A 中的 `usb_bridge` 日志 |
| 路径受阻或障碍观测异常 | 用 `ros2 topic echo /diagnostics/cloud_filter --once` 检查 `near_measured`、`near_projected`、`ground_samples`，结合 `/perception/near_obstacles` 查看实测点及历史补点 |

<a id="reference"></a>

## 9. 启动参数与控制逻辑

在已加载环境的终端执行 `ros2 launch bringup navigation.launch.py --show-args` 查看安装版本的参数。以下为[启动文件](src/bringup/launch/navigation.launch.py)的默认行为。

| 参数 | 用途与默认值 |
|---|---|
| `mode`、`site` | 默认 `mapping`、`maps/site_01`。`mapping` 和 `slam` 新建地图，`prior` 需要 `map.yaml`、`map.pgm`、`global_map.pcd`，`odom` 无需地图 |
| `route`、`runs` | 默认不加载路线，导航记录写入 `output/runs/`。`mapping` 只支持手推和键盘，不接受路线或点选目标 |
| `lidar`、`vehicle` | 指定雷达 JSON 和车辆 YAML，覆盖[工作区配置](#setup) |
| `rviz`、`use_sim_time` | 默认 `true`、`false`。SSH 示例关闭 RViz，离线回放启用仿真时钟 |
| `port` | 默认留空。整车启动时只有 `input:=live`、`use_sim_time:=false`、`calibrated: true` 且指定串口才打开 USB |
| `input` | 默认 `live` 连接 MID-360。`raw` 接收 `/livox/lidar` 与 `/livox/imu`，`sensors` 接收 `/sensors/lidar/points` 与 `/sensors/imu/data`，`processed` 建图使用同刻的 `/odom` 与 `/odometry/cloud_body`。键盘和导航还需对应状态与 TF，导航需要障碍观测 |

<details>
<summary>定位、规划与速度控制</summary>

- **坐标变换**　DALIO 发布 `/odom` 和 `odom → base_link`。建图时由 `mapping` 发布 `map → odom`，先验导航时由 `localization` 发布。相对导航直接使用 `odom`。
- **导航避障**　[Nav2](src/navigation/nav2_config/config/nav2.yaml) 使用 SmacPlanner2D 和 MPPI Omni。多路点路线沿相邻点连线跟踪。受阻先等待，再尝试绕行并回到路线，保留必经点。全局和局部代价地图都接收实测障碍与近场点云。盲区补点参与标记，仅用实测射线清障。
- **动态清障**　`prior` 和 `slam` 共用[全局障碍层](src/navigation/nav2_config/src/observed_layer.cpp)。同一格连续 3 帧有有效雷达射线穿过，且没有障碍命中，才会清除规划中的旧占用并更新膨胀区。新命中立即标记，重复帧、射线终点和遮挡后方不计入清障。地图尺寸、原点或分辨率变化，以及定位明显跳变时重新确认。修正只保留在本次导航的代价地图中，不回写 `/map`、定位点云或地图文件。
- **规划与膨胀半径**　全局和局部代价地图共用车辆配置。车体外接圆半径加 `planning_margin` 得到规划半径，50 cm 方形车体加 2 cm 余量后约为 37.4 cm。`inflation_radius` 从障碍物起算，默认 60 cm，最小取规划半径。两者之间的区域可通行，越靠近障碍代价越高。未设置 `inflation_radius` 时仍兼容旧的相对余量 `inflation_margin`。
- **雷达盲区**　光心高 0.40 m、水平安装时，按 [MID-360 下视角](https://www.livoxtech.com/cn/mid-360/specs) 7° 估算最近地面回波约 3.26 m。近场半径 1.40 m，使用[车辆配置](#setup)中的障碍高度范围。里程计保留已见后进入盲区的低障碍。初始就在盲区的物体可能漏检，移走的物体可能保留到重新进入视场。地面点数只作诊断。
- **控制权**　[任务节点](src/navigation/mission/mission.py)从 `/teleop/velocity` 和 `/nav/velocity` 中选择一路，限速后直发 `/cmd_vel`。两种模式的速度输出端均无独立的近场停车判定。键盘控制无需等待障碍观测，操作者需留意低矮障碍和台阶。
- **感知暂停**　里程计或先验定位暂时降级时清除旧速度。导航还会在障碍观测短时未配对时暂停。恢复后键盘需重新按键，导航重新规划到未通过的必经点。暂停持续 0.30 s 时结束任务，数据超时、定位丢失或底盘故障可更早结束任务。

</details>

<a id="architecture"></a>

## 10. 项目结构

MID-360 提供点云和内置 IMU 数据，DALIO 估计车体运动，Nav2 规划路径并控制全向移动。车载机通过 USB CDC 发送车体速度，RoboMaster C 板负责授权、全向轮解算和电机控制。

```text
MHD-Car_ws/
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
│   │   ├── mission/                  # YAML 路线、Foxglove / RViz 目标、键盘接管与任务记录
│   │   └── nav2_config/              # SmacPlanner2D、MPPI Omni、全局和局部代价地图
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
├── .local/                           # 车载机雷达与车辆配置
├── maps/                             # 每个场地一套地图
└── output/                           # 任务 CSV、录包与测试结果
```

`.local/`、`maps/` 和 `output/` 保留在车载机，首次克隆后按需生成。

[启动文件](src/bringup/launch/navigation.launch.py) · [依赖与源码来源](dependencies/README.md) · [USB V1 交接文档](docs/usb_protocol.md) · [C 板固件](NavigationCar/README.md) · [轮组布局](NavigationCar/Docs/omni_layout.md)
