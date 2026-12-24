#pragma once

#include <Eigen/Core>
#include <vector>

namespace dalio {
// 核心只读取由 ROS 2 前端校验的参数，不加载上游手持设备配置。
struct LaserMappingConfig {
    int threads, max_iteration;
    double filter_size_surf, esti_plane_threshold, plane_threshold, select_point_svd_threshold;
    double acc_cov, gyr_cov, b_acc_cov, b_gyr_cov, lidar_meas_cov;
    bool degradation_inhibition, voxel_full_scan_update;
    double voxel_size, voxel_planarity_threshold;
    int voxel_max_layer;
    std::vector<int> layer_point_size;
    std::vector<Eigen::Vector3d> nearby_grids_voxel_;
    Eigen::Matrix3d offset_R_L_I_;
    Eigen::Vector3d offset_T_L_I_;
    Eigen::Matrix4d PX4_T_I_ = Eigen::Matrix4d::Identity();  // IMU 到 base_link
    Eigen::Matrix4d Horizon_T_PX4_ = Eigen::Matrix4d::Identity();
    bool gravity_align_en_ = false;
    static constexpr int lidar_type_ = 1;
    static constexpr double original_freq_ = 10.0;
    static constexpr bool imu_prop_enable_ = false;
    static constexpr bool dense_publish_en = false;
};
}  // namespace dalio
