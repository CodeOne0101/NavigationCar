// Dog 修改于 2026-12-19，接收已配对观测并提供状态与诊断接口。见 core/SOURCE.md。
#pragma once

#include <pcl/filters/voxel_grid.h>

#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <vector>

#include "common_lib.h"
#include "imu_processing.hpp"
#include "dalio_config.hpp"
#include "log_utils.hpp"
#include "multi_map.hpp"

namespace dalio {

/**
 * @brief DALIO odometry core: iterated ESKF with degeneracy-aware batch selection and MultiMap.
 *
 * Dog 前端将已配对的扫描和 IMU 数据传给 RunMappingOnce(group)，成功后从 state() 读取状态，
 * 核对位姿有效性后调用 VoxelMapIncremental() 更新地图。
 *
 * Threads: RunMappingOnce(), VoxelMapIncremental(), GetImuUpdatePose() and the point cloud getters run in the
 * mapping thread; RunImuPropOnce() and GetImuPropPose() may run concurrently in a propagation thread. All state
 * shared between the two threads is guarded by the buffer mutex.
 *
 * Frames: L LiDAR ("body" in scan/point names), I IMU, W LIO world frame (the first IMU frame; "world" in scan/point
 * names). Published outputs use the output world frame O (the first PX4 frame, gravity-aligned with
 * common/gravity_align_en, see GravityAlignment()) and the output body frame B (the PX4 frame rotated by
 * calibration/level_horizon, the child frame of the published pose): pose O_T_B = O_T_W W_T_I I_T_B with the fixed
 * transforms of ComputeOutputFrames(). Poses, velocities and point clouds all use this one chain.
 */
class LaserMappingCore {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    explicit LaserMappingCore(const std::shared_ptr<LaserMappingConfig>& cfg, std::shared_ptr<std::mutex> buffer_mutex);

    // Input buffers, filled by the ROS interface while holding the buffer mutex.
    std::deque<double> time_buffer_;                // scan start times [s]
    std::deque<PointCloudXYZI::Ptr> lidar_buffer_;  // preprocessed scans (LiDAR frame)
    std::deque<CommonImu> imu_buffer_;              // IMU samples for the ESKF

    /**
     * @brief Process the next buffered LiDAR scan: IMU propagation and undistortion, batch selection, ESKF update.
     * @return a RetCode: RET_SUCCESS after a state update, RET_SYNC_FAIL if no complete scan is buffered yet.
     */
    // 项目已按整数纳秒完成配对。原始帧尾独立于抽点后的末点。
    int RunMappingOnce(MeasureGroup group);
    const StatesGroup& state() const { return state_; }
    size_t matches() const { return corr_pts_.size(); }
    size_t filtered() const { return scan_down_body_->size(); }
    size_t selected() const { return scan_down_body_selected_->size(); }
    int batches() const { return batches_; }
    int weak_directions() const { return weak_directions_; }
    /// Insert the current scan into the map at the updated pose (call after RET_SUCCESS): the downsampled scan, or
    /// with voxel/full_scan_update every undistorted point of the scan.
    void VoxelMapIncremental();

    /// Record a new IMU sample: its time for the scan synchronization and, with imu_propagate/enable, the sample
    /// for the IMU-rate propagation (call while holding the buffer mutex, after adding it to imu_buffer_).
    void SetNewestImu(const CommonImu& imu_in);
    /**
     * @brief IMU-rate propagation step, called periodically (more often than the IMU rate): from a timer thread in
     * ROS1, from the single executor thread in ROS2.
     *
     * After a new ESKF state, restarts from it at its scan end and integrates every buffered IMU sample received
     * since then, one by one; otherwise integrates the samples received since the last call.
     * @return true if the propagated state reached a newer IMU sample than at the previous true return.
     */
    bool RunImuPropOnce();

    /// Pose, velocity and time of the IMU-rate propagated state; pose and velocity in the output frame.
    void GetImuPropPose(M4D& imu_state, V3D& imu_vel, double& timestamp) const;
    /// Pose, velocity and time of the latest ESKF update; pose and velocity in the output frame.
    void GetImuUpdatePose(M4D& imu_state, V3D& imu_vel, double& timestamp) const;

    // Point clouds of the latest update, for visualization and map export (call after RET_SUCCESS).
    /// With dense_publish_en the full undistorted scan, else the downsampled scan; in the output world frame O.
    void GetWorldFramePoint(PointCloudXYZI::Ptr& cloud_world) const;
    /// Undistorted scan in the output body frame B (the child frame of the published pose).
    void GetBodyFramePoint(PointCloudXYZI::Ptr& cloud_body) const;
    /// Points used in the last ESKF update, in the output world frame O.
    void GetWorldFrameEffectPoint(PointCloudXYZI::Ptr& cloud_effect) const;
    /// MultiMap anchor points in the output world frame O.
    void GetVoxelMapPoint(PointCloudXYZI::Ptr& cloud_show) const;

    int GetFrameNum() const { return frame_num_; }
    LogOneState& accessLogState() { return log_state_; }

   private:
    /// Fixed transforms between the internal and the published frames.
    struct OutputFrames {
        M4D O_T_W = M4D::Identity();  // LIO world frame W -> output world frame O
        M4D I_T_B = M4D::Identity();  // output body frame B -> IMU frame I
    };
    static OutputFrames ComputeOutputFrames(const LaserMappingConfig& cfg, const M4D& G_T_PX4);

    int batches_ = 0, weak_directions_ = 0;
    bool SyncPackages();
    void GravityAlignment();
    bool PointSelectionEvaluation();
    void StateUpdate();

    bool FitNearestPlane(const PointType& point_world, VV3D& points_near, V4D& plane_coef) const;
    bool AcceptResidual(const PointType& point_body, float residual) const;
    V3D RotationJacobian(const V3D& point_body, const V3D& normal) const;
    std::vector<MapPoint> ScanToWorldMapPoints(const PointCloudXYZI& scan_body) const;

    void HandOverToPropagation();
    void PropagateImuOnce(StatesGroup& prop_state, double dt, V3D acc, V3D gyr) const;
    void StateToOutputFrame(const StatesGroup& s, const V3D& gyr, M4D& pose, V3D& vel) const;

    void PointBodyToWorld(const PointType& pi, PointType& po) const;
    M4D LidarToImu() const;
    M4D LidarToOutputWorld() const;

    std::shared_ptr<LaserMappingConfig> cfg_;
    std::shared_ptr<std::mutex> buffer_mutex_;  // guards the input buffers and the IMU-rate propagation state
    std::shared_ptr<ImuProcess> p_imu_;
    std::shared_ptr<VoxelMap> voxel_map_;   // MultiMap
    pcl::VoxelGrid<PointType> voxel_scan_;  // downsampling filter for the current scan
    LogOneState log_state_;
    // Written by the mapping thread before the first ESKF hand-over (GravityAlignment()), constant afterwards.
    OutputFrames out_;

    // Current scan.
    MeasureGroup measures_;  // LiDAR scan with its IMU samples
    PointCloudXYZI::Ptr scan_undistort_{new PointCloudXYZI()};
    PointCloudXYZI::Ptr scan_down_body_{new PointCloudXYZI()};
    PointCloudXYZI::Ptr scan_down_body_selected_{new PointCloudXYZI()};  // points of the selected batches
    PointCloudXYZI::Ptr scan_down_world_selected_{new PointCloudXYZI()};

    // Plane correspondences, indexed like scan_down_body_selected_.
    std::vector<VV3D> nearest_points_;
    VV4D plane_coef_;
    std::vector<uint8_t> point_selected_surf_;  // byte mask (written from OpenMP loops)
    std::vector<double> residuals_;             // point-to-plane distances
    VV4D corr_pts_;                             // matched points: xyz in the LiDAR frame, w = residual
    VV4D corr_norm_;                            // planes of the matched points

    // ESKF.
    StatesGroup state_;
    StatesGroup state_propagated_;  // prior from IMU propagation
    // Projector V_f V_f^T onto the well-constrained pose subspace.
    Eigen::Matrix<double, 6, 6> H_project_ = Eigen::Matrix<double, 6, 6>::Identity();

    // Scan / IMU synchronization.
    double lidar_end_time_ = 0.0;
    double last_timestamp_imu_ = 0.0;
    bool lidar_pushed_ = false;
    double lidar_mean_scantime_ = 0.0;
    int scan_num_ = 0;

    bool flg_first_scan_ = true;
    int frame_num_ = 0;
    int count_down_sample_point_enough_ = 0;  // consecutive scans with enough downsampled points
    bool gravity_align_finished_ = false;

    V3D update_gyr_ = V3D::Zero();  // bias-corrected angular rate at the latest ESKF update (IMU frame)

    // IMU-rate propagation, shared between the mapping and the propagation thread: guarded by buffer_mutex_.
    std::deque<CommonImu> prop_imu_buffer_;  // IMU history from the latest ESKF state on (bounded in time)
    StatesGroup latest_ekf_state_;           // latest ESKF state handed over by the mapping thread
    double latest_ekf_time_ = 0.0;           // its time (scan end)
    V3D latest_ekf_gyr_ = V3D::Zero();       // its bias-corrected angular rate
    double prop_acc_norm_ = 1.0;             // accelerometer norm at rest (see ImuProcess::IMU_mean_acc_norm_)
    bool state_update_flg_ = false;          // latest_ekf_state_ has not been taken over by the propagation yet
    bool prop_started_ = false;              // imu_propagate_ starts from an ESKF state
    StatesGroup imu_propagate_;              // propagated state, timestamp = time of the last integrated sample
    V3D prop_gyr_ = V3D::Zero();             // bias-corrected angular rate of the last integrated sample
    double prop_output_time_ = 0.0;          // imu_propagate_.timestamp at the previous true RunImuPropOnce()
};

}  // namespace dalio
