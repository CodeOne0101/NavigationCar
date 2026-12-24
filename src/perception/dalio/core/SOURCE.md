# DALIO 与 MultiMap 源码来源

本目录保留 Dog 里程计使用的算法核心。上游版本固定在以下提交，构建直接读取本目录。

| 项目 | 版本 | 收录范围 |
|---|---|---|
| [HKU MaRS DALIO](https://github.com/hku-mars/DALIO) | `hku-mars/DALIO_code` · `e740a3d5e10ad317dbd4a9ebae013b8115490af9` | `include/` 与 `src/` 中的点云匹配、滤波和 IMU 处理 |
| [HKU MaRS MultiMap](https://github.com/hku-mars/MultiMap) | `159c96962328aeedd32a69ed28690802a7763402` | 上述 DALIO 版本所用的局部地图，位于 `multi_map/` |

2026-12-19，Dog 项目将原有 ROS 2 适配补丁合入以下三个文件。

- `include/laser_mapping_core.hpp` 接收配对后的传感器观测，提供状态和诊断接口。
- `src/laser_mapping_core.cpp` 采用前端提供的帧尾与线程数，检查匹配点数和滤波状态。
- `src/imu_processing.cpp` 使用静止初始化窗口，处理瞬时扫描和时间重叠的扫描。

两个上游项目均标注为 GPL-3.0-only，共用本目录的 [LICENSE](LICENSE)。MultiMap 中的 `robin_hood.h` 保留 Martin Ankerl 的 MIT 许可与版权声明。源文件中保留了 MultiMap 对 VoxelMap 的修改说明。

算法论文见 [Zhu 等，DALIO，IEEE/ASME Transactions on Mechatronics，2026](https://doi.org/10.1109/TMECH.2026.3743676)。
