// Dog 修改于 2026-12-19，适配静止初始化、瞬时扫描和扫描时间重叠。见 core/SOURCE.md。
#include "imu_processing.hpp"

#include <algorithm>

namespace dalio {

namespace {
// Number of IMU samples averaged to initialize gravity and the accelerometer scale.
constexpr int MAX_INI_COUNT = 200;
}  // namespace

void ImuProcess::SetExtrinsic(const M3D &rot, const V3D &trans) {
    offset_R_L_I_ = rot;
    offset_T_L_I_ = trans;
}

void ImuProcess::SetGyrCov(const V3D &scaler) { cov_gyr_ = scaler; }

void ImuProcess::SetAccCov(const V3D &scaler) { cov_acc_ = scaler; }

void ImuProcess::SetGyrBiasCov(const V3D &b_g) { cov_bias_gyr_ = b_g; }

void ImuProcess::SetAccBiasCov(const V3D &b_a) { cov_bias_acc_ = b_a; }

void ImuProcess::IMU_init(const MeasureGroup &meas, StatesGroup &state) {
    VLOG(1) << "IMU initializing: " << double(init_iter_num_) / MAX_INI_COUNT * 100 << " %";

    // Running mean of the accelerometer, seeded with the very first sample.
    if (init_iter_num_ == 1) mean_acc_ = meas.imu_.front().acc;
    for (const auto &imu : meas.imu_) {
        mean_acc_ += (imu.acc - mean_acc_) / init_iter_num_;
        init_iter_num_++;
    }

    state.gravity = -mean_acc_ / mean_acc_.norm() * G_m_s2;
    state.rot_end = Eye3d;
    // 前端一次交付通过静止检查的初始化窗口。
    state.bias_g.setZero();
    for (const auto &imu : meas.imu_) state.bias_g += imu.gyro;
    state.bias_g /= static_cast<double>(meas.imu_.size());
    last_lidar_end_time_ = meas.lidar_end_time_;
    last_imu_ = meas.imu_.back();
}

void ImuProcess::propagation_and_undist(const MeasureGroup &meas, StatesGroup &state, PointCloudXYZI &pcl_out) {
    pcl_out = std::move(*meas.lidar_);
    // Prepend the last IMU sample of the previous scan so that propagation starts at the previous scan end.
    auto v_imu = meas.imu_;
    v_imu.push_front(last_imu_);
    double imu_end_time = v_imu.back().timestamp;
    double pcl_beg_time = meas.lidar_beg_time_;

    // 输入已校验逐点时间单调，保留相同偏移的点序。
    double pcl_end_time = meas.lidar_end_time_;
    if (pcl_end_time <= pcl_beg_time && !pcl_out.points.empty()) {
        pcl_end_time = pcl_beg_time + pcl_out.points.back().curvature / double(1000);
    }

    IMUpose_.clear();
    IMUpose_.push_back({last_lidar_end_time_ - pcl_beg_time, acc_s_last_, angvel_last_, state.vel_end, state.pos_end, state.rot_end});

    // Forward propagation of the state and covariance at each IMU sample.
    V3D acc_imu(acc_s_last_), angvel_avr(angvel_last_), acc_avr(Zero3d), vel_imu(state.vel_end), pos_imu(state.pos_end);
    M3D R_imu(state.rot_end);

    Eigen::MatrixXd F_x(18, 18), cov_w(options::DIM_STATE, options::DIM_STATE);

    double dt = 0.0;
    for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++) {
        const auto &head = *(it_imu);
        const auto &tail = *(it_imu + 1);

        if (tail.timestamp < last_lidar_end_time_) continue;

        angvel_avr = 0.5 * (head.gyro + tail.gyro);
        acc_avr = 0.5 * (head.acc + tail.acc);

        angvel_avr -= state.bias_g;
        acc_avr = acc_avr / IMU_mean_acc_norm_ * G_m_s2 - state.bias_a;

        // The first interval is clipped to start at the previous scan end.
        dt = head.timestamp < last_lidar_end_time_ ? tail.timestamp - last_lidar_end_time_
                                                   : tail.timestamp - head.timestamp;

        // Covariance propagation
        M3D Exp_f = Exp(angvel_avr, dt);
        M3D acc_avr_skew = SKEW_SYM_MATRIX(acc_avr);

        F_x.setIdentity();
        cov_w.setZero();

        F_x.block<3, 3>(0, 0) = Exp(angvel_avr, -dt);
        F_x.block<3, 3>(0, 9) = -Eye3d * dt;
        F_x.block<3, 3>(3, 6) = Eye3d * dt;
        F_x.block<3, 3>(6, 0) = -R_imu * acc_avr_skew * dt;
        F_x.block<3, 3>(6, 12) = -R_imu * dt;
        F_x.block<3, 3>(6, 15) = Eye3d * dt;

        cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr_ * dt * dt;
        cov_w.block<3, 3>(6, 6) = R_imu * cov_acc_.asDiagonal() * R_imu.transpose() * dt * dt;
        cov_w.block<3, 3>(9, 9).diagonal() = cov_bias_gyr_ * dt * dt;
        cov_w.block<3, 3>(12, 12).diagonal() = cov_bias_acc_ * dt * dt;

        state.cov.block<18, 18>(0, 0) = F_x * state.cov.block<18, 18>(0, 0) * F_x.transpose();
        state.cov += cov_w;

        // State propagation (world frame)
        R_imu = R_imu * Exp_f;
        acc_imu = R_imu * acc_avr + state.gravity;
        pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
        vel_imu = vel_imu + acc_imu * dt;

        angvel_last_ = angvel_avr;
        acc_s_last_ = acc_imu;
        double offs_t = tail.timestamp - pcl_beg_time;
        IMUpose_.push_back({offs_t, acc_imu, angvel_avr, vel_imu, pos_imu, R_imu});
    }

    // Propagate from the last IMU sample to the scan end time.
    double sign = pcl_end_time > imu_end_time ? 1.0 : -1.0;
    dt = sign * (pcl_end_time - imu_end_time);
    state.vel_end = vel_imu + sign * acc_imu * dt;
    state.rot_end = R_imu * Exp(V3D(sign * angvel_avr), dt);
    state.pos_end = pos_imu + sign * vel_imu * dt + sign * 0.5 * acc_imu * dt * dt;

    last_imu_ = meas.imu_.back();
    last_lidar_end_time_ = pcl_end_time;

    if (pcl_beg_time == pcl_end_time || pcl_out.empty() || IMUpose_.size() <= 1) return;

    // Backward propagation: transform every point into the LiDAR frame at the scan end.
    auto it_pcl = pcl_out.points.end() - 1;
    bool pcl_done = false;
    for (auto it_kp = IMUpose_.end() - 1; it_kp != IMUpose_.begin() && !pcl_done; it_kp--) {
        const ImuPose &head = *(it_kp - 1);  // IMU pose at t_i; undistorts the points with time > t_i
        const ImuPose &tail = *it_kp;        // rates of the interval (t_i, t_{i+1}]
        while (!pcl_done) {
            const double point_offset_time = it_pcl->curvature / double(1000);
            // 重叠段使用前帧终点的状态反向补偿。
            if (it_kp != IMUpose_.begin() + 1 && point_offset_time <= head.offset_time) {
                break;
            }
            dt = point_offset_time - head.offset_time;
            const auto &rates = dt < 0.0 ? head : tail;
            M3D R_i(head.rot * Exp(rates.gyr, dt));
            V3D P_i = head.pos + head.vel * dt + 0.5 * rates.acc * dt * dt;
            V3D p_in(it_pcl->x, it_pcl->y, it_pcl->z);
            V3D P_compensate =
                offset_R_L_I_.transpose() *
                (state.rot_end.transpose() * (R_i * (offset_R_L_I_ * p_in + offset_T_L_I_) + P_i - state.pos_end) -
                 offset_T_L_I_);
            it_pcl->x = P_compensate(0);
            it_pcl->y = P_compensate(1);
            it_pcl->z = P_compensate(2);
            if (it_pcl == pcl_out.points.begin()) {
                pcl_done = true;
            } else {
                --it_pcl;
            }
        }
    }
}

void ImuProcess::Process(const MeasureGroup &meas, StatesGroup &state, const PointCloudXYZI::Ptr &pcl_un) {
    if (meas.imu_.empty()) return;

    if (imu_need_init_) {
        IMU_init(meas, state);
        if (init_iter_num_ > MAX_INI_COUNT) {
            imu_need_init_ = false;
            LOG(INFO) << "IMU initialization done, gravity: " << state.gravity[0] << " " << state.gravity[1] << " "
                      << state.gravity[2] << ", acc norm: " << mean_acc_.norm();
            IMU_mean_acc_norm_ = mean_acc_.norm();
        }
        return;
    }

    propagation_and_undist(meas, state, *pcl_un);
}

}  // namespace dalio
