# 构建依赖与源码来源

使用 Ubuntu 22.04、ROS 2 Humble、系统 Python 3 和 C++17。在已配置 ROS 2 软件源的机器上可检查下列依赖。

```bash
sudo apt install build-essential cmake python3-colcon-common-extensions python3-yaml python3-numpy \
  ros-humble-desktop ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-mppi-controller \
  ros-humble-nav2-collision-monitor ros-humble-nav2-smac-planner ros-humble-gtsam ros-humble-teleop-twist-keyboard \
  ros-humble-pcl-conversions ros-humble-rosbag2 libpcl-dev libeigen3-dev libgoogle-glog-dev \
  libyaml-cpp-dev libssl-dev libomp-dev
```

运行根目录的 `bash scripts/build.bash`。SDK 只装到工作空间的 `build/livox-sdk/prefix`，之后由 colcon 编译 ROS 包和 small_gicp。运行时使用 `source scripts/setup.bash`。构建过程无需访问 GitHub 或加载另一个项目的安装目录。

| 内容 | 来源 |
|---|---|
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) | `c0796f04c143143899c87a773d9f6b7136453c0b`，保留源码和许可证 |
| [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) | `21445540f0d100dc86a7e6df312dd70bbdb4afdf`，使用 ROS 2 包清单 |
| [small_gicp](https://github.com/koide3/small_gicp) | `57c1106daf83c2c79ee0c58a9c7ed0032298ff4e`，收录 CMake、头文件、源码和许可证 |
| [DALIO](https://github.com/hku-mars/DALIO_code) 与 MultiMap | 授权本地版本 `e740a3d5`，由 `dog_vision` 的 ROS 2 移植版接入。见[核心来源与许可](../src/perception/dalio/core/SOURCE.md) |
| 感知与定位 | 从本机 `dog_vision` 的 `9493e5f` 版本选取 MID-360 点云适配、DALIO、地面过滤、配准、Scan Context、位姿图与定位代码，移除外置 IMU 依赖，补充车体过滤、栅格投影和 RViz 初始位姿 |

IMU 单位按 [Livox MID-360 协议](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md) 和本目录驱动的 [InitImuMsg](livox_ros_driver2/src/lddc.cpp) 对照。该版驱动直接传出 g 和 rad/s，适配器只缩放加速度。替换驱动时请检查是否已经转换单位。

导航使用 Humble 的 [MPPI](https://github.com/ros-navigation/navigation2/blob/humble/nav2_mppi_controller/README.md) 和 [Collision Monitor](https://github.com/ros-navigation/navigation2/blob/humble/nav2_collision_monitor/README.md)，参数按本机已安装版本配置。上游源码保留各自的许可文件。
