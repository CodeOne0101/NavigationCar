#ifndef DALIO_IMU_PROCESSING_H
#define DALIO_IMU_PROCESSING_H

#include <vector>

#include "common_lib.h"

namespace dalio {
using namespace common;

/// IMU initialization, forward propagation of the ESKF state and covariance, and motion compensation
/// (undistortion) of each LiDAR scan.
class ImuProcess {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    void SetExtrinsic(const M3D &rot, const V3D &trans);
    void SetGyrCov(const V3D &scaler);
    void SetAccCov(const V3D &scaler);
    void SetGyrBiasCov(const V3D &b_g);
    void SetAccBiasCov(const V3D &b_a);

    /**
     * While initializing, accumulates the static IMU samples to estimate gravity. Afterwards, propagates `state` to
     * the end of the scan and writes the undistorted scan, expressed in the LiDAR frame at the scan end, to
     * `pcl_un`. Does nothing if `meas` contains no IMU sample.
     */
    void Process(const MeasureGroup &meas, StatesGroup &state, const PointCloudXYZI::Ptr &pcl_un);

    /// True while the IMU is still being initialized.
    bool get_init_state() const { return imu_need_init_; }

    double IMU_mean_acc_norm_ = 0.0;  // mean accelerometer norm at rest, used to rescale the accelerometer to m/s^2

   private:
    /// IMU state at one IMU sample; offset_time is relative to the scan begin time [s].
    struct ImuPose {
        double offset_time;
        V3D acc;  // acceleration (world frame)
        V3D gyr;  // bias-corrected angular velocity (body frame)
        V3D vel;
        V3D pos;
        M3D rot;
    };

    void IMU_init(const MeasureGroup &meas, StatesGroup &state);
    void propagation_and_undist(const MeasureGroup &meas, StatesGroup &state, PointCloudXYZI &pcl_out);

    V3D cov_acc_ = V3D(0.1, 0.1, 0.1);
    V3D cov_gyr_ = V3D(0.1, 0.1, 0.1);
    V3D cov_bias_gyr_ = V3D(0.0001, 0.0001, 0.0001);
    V3D cov_bias_acc_ = V3D(0.0001, 0.0001, 0.0001);
    M3D offset_R_L_I_ = M3D::Identity();  // LiDAR-to-IMU extrinsic
    V3D offset_T_L_I_ = V3D::Zero();

    bool imu_need_init_ = true;
    int init_iter_num_ = 1;
    V3D mean_acc_ = V3D::Zero();

    CommonImu last_imu_;
    std::vector<ImuPose> IMUpose_;
    V3D angvel_last_ = V3D::Zero();
    V3D acc_s_last_ = V3D::Zero();
    double last_lidar_end_time_ = 0;
};

}  // namespace dalio

#endif  // DALIO_IMU_PROCESSING_H
