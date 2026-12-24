// Dog 修改于 2026-12-19，适配帧尾、线程配置、匹配诊断和状态检查。见 core/SOURCE.md。
#include "laser_mapping_core.hpp"
#include <sstream>

#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#ifdef MP_EN
#include <omp.h>
#endif

#include "ret_code.hpp"

namespace dalio {

namespace {

constexpr int kNumBatches = 10;               // number of batches of the batch selector
constexpr int kNumPassedBatches = 3;          // batch selection stops once this many batches passed the test
constexpr double kMinNormalizedSigma = 0.04;  // lower bound on sigma_min / number of planar points
constexpr int kMinDownsampledPoints = 10;     // scans with fewer downsampled points are skipped
constexpr int kDenseScanPoints = 150;         // scans with more downsampled points count as dense
// IMU history kept for the IMU-rate propagation when no ESKF state trims it (before the first update or when
// the updates stop) [s]; much longer than the mapping latency.
constexpr double kMaxImuPropHistory = 10.0;  // [s] bound of the IMU-rate propagation history
constexpr double kMaxImuPropGap = 0.05;      // [s] largest IMU gap the propagation integrates in one step

/// Signed distance of @p point_world to @p plane (the point-to-plane residual); sets the point's w to 1.
float PlaneResidual(PointType& point_world, const V4D& plane) {
    auto p = point_world.getVector4fMap();
    p[3] = 1.0;
    return plane.dot(p.cast<double>());
}

}  // namespace

LaserMappingCore::LaserMappingCore(const std::shared_ptr<LaserMappingConfig>& cfg,
                                   std::shared_ptr<std::mutex> buffer_mutex)
    : cfg_(cfg),
      buffer_mutex_(std::move(buffer_mutex)),
      p_imu_(std::make_shared<ImuProcess>()),
      voxel_map_(std::make_shared<VoxelMap>()),
      out_(ComputeOutputFrames(*cfg_, M4D::Identity())) {
    voxel_scan_.setLeafSize(cfg_->filter_size_surf, cfg_->filter_size_surf, cfg_->filter_size_surf);

    p_imu_->SetExtrinsic(cfg_->offset_R_L_I_, cfg_->offset_T_L_I_);
    p_imu_->SetGyrCov(V3D(cfg_->gyr_cov, cfg_->gyr_cov, cfg_->gyr_cov));
    p_imu_->SetAccCov(V3D(cfg_->acc_cov, cfg_->acc_cov, cfg_->acc_cov));
    p_imu_->SetGyrBiasCov(V3D(cfg_->b_gyr_cov, cfg_->b_gyr_cov, cfg_->b_gyr_cov));
    p_imu_->SetAccBiasCov(V3D(cfg_->b_acc_cov, cfg_->b_acc_cov, cfg_->b_acc_cov));

    voxel_map_->setParameters(cfg_->voxel_size, cfg_->voxel_max_layer, cfg_->layer_point_size,
                              cfg_->voxel_planarity_threshold, options::NUM_MATCH_POINTS, cfg_->nearby_grids_voxel_);

    switch (static_cast<LidarType>(cfg_->lidar_type_)) {
        case LidarType::AVIA:
            LOG(INFO) << "LiDAR type: Livox";
            break;
        case LidarType::VELO32:
            LOG(INFO) << "LiDAR type: Velodyne";
            break;
        case LidarType::OUST64:
            LOG(INFO) << "LiDAR type: Ouster";
            break;
        default:
            LOG(WARNING) << "Unknown lidar_type " << cfg_->lidar_type_;
            break;
    }
}

/**
 * Fixed transforms of the published outputs, given the rotation @p G_T_PX4 from the first PX4 frame to the output
 * world frame O (identity without gravity alignment):
 *   O_T_W = G_T_PX4 PX4_T_I   (W, the first IMU frame I0, is rigidly attached to the first PX4 frame)
 *   I_T_B = PX4_T_I^-1 Horizon_T_PX4^-1
 * so that the published pose of state W_T_I is O_T_B = O_T_W W_T_I I_T_B.
 */
LaserMappingCore::OutputFrames LaserMappingCore::ComputeOutputFrames(const LaserMappingConfig& cfg,
                                                                     const M4D& G_T_PX4) {
    OutputFrames out;
    out.O_T_W = G_T_PX4 * cfg.PX4_T_I_;
    out.I_T_B = T_inverse(cfg.PX4_T_I_) * T_inverse(cfg.Horizon_T_PX4_);
    return out;
}

/// Once the IMU is initialized, align the output world frame (origin at the first PX4 frame) with gravity.
/// Runs in the mapping thread before the first ESKF update.
void LaserMappingCore::GravityAlignment() {
    if (p_imu_->get_init_state() || gravity_align_finished_) return;
    gravity_align_finished_ = true;

    // First PX4 frame -> gravity-aligned frame: the smallest rotation that maps gravity (expressed in the first
    // PX4 frame) to -z.
    const V3D gravity_px4 = cfg_->PX4_T_I_.block<3, 3>(0, 0) * state_.gravity;
    M4D G_T_PX4 = M4D::Identity();
    G_T_PX4.block<3, 3>(0, 0) = Eigen::Quaterniond::FromTwoVectors(gravity_px4, V3D(0, 0, -1)).toRotationMatrix();
    out_ = ComputeOutputFrames(*cfg_, G_T_PX4);

    M3D O_R_W = out_.O_T_W.block<3, 3>(0, 0);
    LOG(INFO) << "Gravity alignment done, roll/pitch/yaw [deg]: " << RotMtoEuler(O_R_W).transpose() * 57.3;
}

/// kNN search in MultiMap and local plane fit for one world point.
bool LaserMappingCore::FitNearestPlane(const PointType& point_world, VV3D& points_near, V4D& plane_coef) const {
    voxel_map_->knnSearch(V3D(point_world.x, point_world.y, point_world.z), points_near);
    if (points_near.size() < options::MIN_NUM_MATCH_POINTS) return false;
    // Use a stricter plane test until the scans have been dense for about five seconds.
    if (count_down_sample_point_enough_ > cfg_->original_freq_ * 5) {
        return esti_plane(plane_coef, points_near, cfg_->esti_plane_threshold);
    }
    return esti_plane(plane_coef, points_near, cfg_->esti_plane_threshold * 0.5);
}

/// Accept a point-to-plane match if 1 - 0.9 |residual| / sqrt(range) > plane_threshold.
bool LaserMappingCore::AcceptResidual(const PointType& point_body, float residual) const {
    V3D p_body(point_body.x, point_body.y, point_body.z);
    float score = 1 - 0.9 * std::fabs(residual) / std::sqrt(p_body.norm());
    return score > cfg_->plane_threshold;
}

/// Rotation part of the measurement Jacobian row H_j, i.e. (-u^T R (R_IL p + t_IL)^)^T.
V3D LaserMappingCore::RotationJacobian(const V3D& point_body, const V3D& normal) const {
    V3D point_imu = cfg_->offset_R_L_I_ * point_body + cfg_->offset_T_L_I_;
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRIX(point_imu);
    return point_crossmat * state_.rot_end.transpose() * normal;
}

/**
 * Degeneracy-aware batch selection and degeneracy analysis.
 *
 * The downsampled scan is split into kNumBatches interleaved batches. Batches are matched against the map one
 * by one and the pose part of their Jacobian rows is accumulated in A = H_obs^T H_obs. The scan is localizable
 * once the smallest singular value of A exceeds select_point_svd_threshold and kMinNormalizedSigma per planar
 * point; selection stops after kNumPassedBatches batches passed this test. The selected points and their
 * correspondences are kept for StateUpdate(). If the scan is still degenerate after all batches, H_project_ is
 * set to the projector V_f V_f^T onto the well-constrained subspace, otherwise to the identity.
 *
 * @return false if the first batch has no valid plane correspondence (the remaining batches are then not
 *         evaluated), true otherwise.
 */
bool LaserMappingCore::PointSelectionEvaluation() {
    plane_coef_.clear();
    point_selected_surf_.clear();
    scan_down_body_selected_->clear();

    const PointCloudXYZI& scan = *scan_down_body_;
    const size_t num_points = scan.size();
    PointCloudXYZI::Ptr batch(new PointCloudXYZI());
    PointCloudXYZI::Ptr batch_world(new PointCloudXYZI());
    batch_world->resize(num_points);
    // Correspondences of the current batch (indexed like batch).
    std::vector<VV3D> nearest_points(num_points);
    std::vector<uint8_t> selected(num_points, true);
    VV4D plane_coefs(num_points, V4D::Zero());

    Eigen::Matrix<double, 6, 6> info_mat = Eigen::Matrix<double, 6, 6>::Zero();  // A = H_obs^T H_obs
    Eigen::Matrix<double, 6, 1> sigma;  // singular values of A in descending order
    Eigen::Matrix<double, 6, 1> sigma_normalized;
    Eigen::Matrix<double, 6, 6> U;
    int num_valid = 0;
    int num_batches = 0;
    int num_passed = 0;
    bool localizable = false;

    for (int i = 0; i < kNumBatches; i++) {
        batches_ = ++num_batches;
        // Batch i: every kNumBatches-th point, counted backwards from the (i+1)-th last point. Together the
        // batches cover all points except the first one and the last kNumBatches - 1.
        batch->clear();
        int count = 0;
        for (auto it = scan.end() - i - 1; it != scan.begin(); it--) {
            if ((++count) % kNumBatches == 0) {
                batch->points.push_back(*it);
                scan_down_body_selected_->points.push_back(*it);
            }
        }

#ifdef MP_EN
        omp_set_num_threads(cfg_->threads);
#pragma omp parallel for
#endif
        for (size_t j = 0; j < batch->size(); ++j) {
            const PointType& point_body = batch->points[j];
            PointType& point_world = batch_world->points[j];
            PointBodyToWorld(point_body, point_world);
            selected[j] = FitNearestPlane(point_world, nearest_points[j], plane_coefs[j]) &&
                          AcceptResidual(point_body, PlaneResidual(point_world, plane_coefs[j]));
        }

        // Accumulate the pose part H_j^pose of the Jacobian rows: A += H_obs^T H_obs.
        for (size_t j = 0; j < batch->size(); j++) {
            if (!selected[j]) continue;
            V3D normal(plane_coefs[j][0], plane_coefs[j][1], plane_coefs[j][2]);
            V3D A = RotationJacobian(batch->points[j].getVector3fMap().cast<double>(), normal);
            Eigen::VectorXd h_row(6);
            h_row << VEC_FROM_ARRAY(A), normal[0], normal[1], normal[2];
            info_mat += h_row * h_row.transpose();
            num_valid++;
        }
        if (num_valid == 0) return false;

        Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(info_mat, Eigen::ComputeFullU);
        sigma = svd.singularValues();
        U = svd.matrixU();
        sigma_normalized = sigma / num_valid;
        plane_coef_.insert(plane_coef_.end(), plane_coefs.begin(), plane_coefs.begin() + batch->size());
        point_selected_surf_.insert(point_selected_surf_.end(), selected.begin(), selected.begin() + batch->size());

        // Localizability test on the smallest singular value
        if (sigma_normalized[5] > kMinNormalizedSigma && sigma[5] > cfg_->select_point_svd_threshold) {
            localizable = true;
            if (++num_passed == kNumPassedBatches) break;
        }
    }

    if (localizable) {
        H_project_.setIdentity();
        VLOG(1) << "Batch selection: " << num_batches << "/" << kNumBatches << " batches, " << num_valid
                << " planar points, singular values " << sigma.transpose();
        return true;
    }

    // Degenerate with all batches: keep the directions whose singular value exceeds the threshold.
    Eigen::Matrix<double, 6, 6> S = Eigen::Matrix<double, 6, 6>::Zero();
    int num_degenerate = 0;
    for (int k = 0; k < 6; k++) {
        if (sigma(k) > cfg_->select_point_svd_threshold) {
            S(k, k) = 1.0;
        } else {
            num_degenerate++;
        }
    }
    if (num_degenerate == 0) {
        H_project_.setIdentity();
        return true;
    }
    weak_directions_ = num_degenerate;
    H_project_ = U * S * U.transpose();
    std::ostringstream sigma_text;
    sigma_text << sigma.transpose();  // format in its own stream: the glog stream may still have a fill character
    VLOG(1) << "Degenerate scan: " << num_degenerate << " of 6 pose directions below the threshold, singular values "
              << sigma_text.str();
    VLOG(1) << "Singular vectors of A:\n" << U;
    return true;
}

/**
 * Iterated ESKF update with the selected points. The first iteration reuses the correspondences of the batch
 * selection. With common/degradation_inhibition, the pose columns of each Jacobian row are projected onto the
 * well-constrained subspace, H_j <- H_j V_f V_f^T (degeneracy suppression).
 */
void LaserMappingCore::StateUpdate() {
    const size_t num_points = scan_down_body_selected_->size();
    scan_down_world_selected_->resize(num_points);
    nearest_points_.resize(num_points);
    residuals_.resize(num_points, 0);

    Eigen::SparseMatrix<double> I_STATE(options::DIM_STATE, options::DIM_STATE);
    Eigen::SparseMatrix<double> H_T_H(options::DIM_STATE, options::DIM_STATE);
    Eigen::SparseMatrix<double> G(options::DIM_STATE, options::DIM_STATE);
    I_STATE.setIdentity();
    Eigen::Matrix<double, options::DIM_STATE, 1> solution;
    bool nearest_search_en = false;
    int rematch_num = 0;
    const double meas_cov_inv = 1.0 / cfg_->lidar_meas_cov;  // R^-1, R = mapping/lidar_meas_cov (default 0.001)

    for (int iter = 0; iter < cfg_->max_iteration; iter++) {
        // Residuals at the current estimate; correspondences are searched again only after a rematch request.
#ifdef MP_EN
        omp_set_num_threads(cfg_->threads);
#pragma omp parallel for
#endif
        for (size_t i = 0; i < num_points; ++i) {
            const PointType& point_body = scan_down_body_selected_->points[i];
            PointType& point_world = scan_down_world_selected_->points[i];
            PointBodyToWorld(point_body, point_world);
            if (nearest_search_en) {
                point_selected_surf_[i] = FitNearestPlane(point_world, nearest_points_[i], plane_coef_[i]);
            }
            if (point_selected_surf_[i]) {
                float residual = PlaneResidual(point_world, plane_coef_[i]);
                residuals_[i] = residual;
                point_selected_surf_[i] = AcceptResidual(point_body, residual);
            }
        }

        int effect_feat_num = 0;
        corr_pts_.resize(num_points);
        corr_norm_.resize(num_points);
        for (size_t i = 0; i < num_points; i++) {
            if (!point_selected_surf_[i]) continue;
            corr_norm_[effect_feat_num] = plane_coef_[i];
            corr_pts_[effect_feat_num] = scan_down_body_selected_->points[i].getVector4fMap().cast<double>();
            corr_pts_[effect_feat_num][3] = residuals_[i];
            effect_feat_num++;
        }
        corr_pts_.resize(effect_feat_num);
        corr_norm_.resize(effect_feat_num);
        if (effect_feat_num < options::NUM_MATCH_POINTS) return;

        // Measurement Jacobian H, H^T R^-1 (R = lidar_meas_cov I) and measurement vector
        Eigen::SparseMatrix<double> Hsub(effect_feat_num, options::DIM_STATE);
        Eigen::SparseMatrix<double> Hsub_T_R_inv(options::DIM_STATE, effect_feat_num);
        Eigen::VectorXd meas_vec(effect_feat_num);
        std::vector<Eigen::Triplet<double>> triplets_H;
        std::vector<Eigen::Triplet<double>> triplets_H_T;
        for (int i = 0; i < effect_feat_num; ++i) {
            V3D normal = corr_norm_[i].head<3>();
            V3D A = RotationJacobian(corr_pts_[i].head<3>(), normal);
            Eigen::Matrix<double, 1, 6> h_row;
            h_row << VEC_FROM_ARRAY(A), normal[0], normal[1], normal[2];
            Eigen::Matrix<double, 1, 6> h_row_used;
            if (cfg_->degradation_inhibition) {
                h_row_used = h_row * H_project_;
            } else {
                h_row_used = h_row;
            }
            for (int j = 0; j < 6; ++j) {
                triplets_H.push_back(Eigen::Triplet<double>(i, j, h_row_used(j)));
                triplets_H_T.push_back(Eigen::Triplet<double>(j, i, h_row_used(j) * meas_cov_inv));
            }
            meas_vec(i) = -corr_pts_[i][3];
        }
        Hsub.setFromTriplets(triplets_H.begin(), triplets_H.end());
        Hsub_T_R_inv.setFromTriplets(triplets_H_T.begin(), triplets_H_T.end());

        // Iterated Kalman update: K = (H^T R^-1 H + P^-1)^-1 H^T R^-1, dx = K z + (I - K H)(x_prior - x)
        H_T_H = Hsub_T_R_inv * Hsub;
        Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;
        solver.compute(H_T_H + state_.cov.inverse());
        if (solver.info() != Eigen::Success) throw std::runtime_error("DALIO 协方差分解失败");
        auto HTH_P_inv = solver.solve(I_STATE);
        Eigen::SparseMatrix<double> K(options::DIM_STATE, effect_feat_num);
        K = HTH_P_inv * Hsub_T_R_inv;

        auto vec = state_propagated_ - state_;
        solution = K * meas_vec + vec - K * Hsub * vec;
        if (!solution.allFinite()) throw std::runtime_error("DALIO 非有限状态增量");
        state_ += solution;
        V3D rot_add = solution.block<3, 1>(0, 0);
        V3D T_add = solution.block<3, 1>(3, 0);
        bool converged = (rot_add.norm() * 57.3 < 0.001) && (T_add.norm() * 100 < 0.002);

        // Search correspondences again after convergence, and before the last iteration if not done yet.
        nearest_search_en = converged || (rematch_num == 0 && iter == cfg_->max_iteration - 2);
        if (nearest_search_en) rematch_num++;

        // Stop after the second rematch or at the last iteration, with the covariance update P = (I - K H) P.
        if (rematch_num >= 2 || iter == cfg_->max_iteration - 1) {
            G = K * Hsub;
            state_.cov = (I_STATE - G) * state_.cov;
            break;
        }
    }
}

/// Hand the updated state over to the IMU-rate propagation (RunImuPropOnce() in the propagation thread).
void LaserMappingCore::HandOverToPropagation() {
    if (!cfg_->imu_prop_enable_) return;
    std::lock_guard<std::mutex> lock(*buffer_mutex_);
    latest_ekf_state_ = state_;
    latest_ekf_time_ = lidar_end_time_;
    latest_ekf_gyr_ = update_gyr_;
    prop_acc_norm_ = p_imu_->IMU_mean_acc_norm_;
    state_update_flg_ = true;
}

/// Pop the next LiDAR scan together with the IMU samples up to its end time; false if the data is incomplete.
bool LaserMappingCore::SyncPackages() {
    std::lock_guard<std::mutex> lock(*buffer_mutex_);
    if (lidar_buffer_.empty() || imu_buffer_.empty()) return false;

    if (!lidar_pushed_) {
        measures_.lidar_ = lidar_buffer_.front();
        measures_.lidar_beg_time_ = time_buffer_.front();
        // Scan end time from the per-point time offsets (curvature, in ms); scans that look too short use the
        // running mean scan duration instead.
        if (measures_.lidar_->points.size() <= 1) {
            LOG(WARNING) << "Too few points in the input scan";
            lidar_end_time_ = measures_.lidar_beg_time_ + lidar_mean_scantime_;
        } else if (measures_.lidar_->points.back().curvature / 1000.0 < 0.5 * lidar_mean_scantime_) {
            lidar_end_time_ = measures_.lidar_beg_time_ + lidar_mean_scantime_;
        } else {
            scan_num_++;
            double scan_time = measures_.lidar_->points.back().curvature / 1000.0;
            lidar_end_time_ = measures_.lidar_beg_time_ + scan_time;
            lidar_mean_scantime_ += (scan_time - lidar_mean_scantime_) / scan_num_;
        }
        measures_.lidar_end_time_ = lidar_end_time_;
        lidar_pushed_ = true;
    }

    // Wait until the IMU data covers the whole scan.
    if (last_timestamp_imu_ < lidar_end_time_) return false;

    double imu_time = imu_buffer_.front().timestamp;
    measures_.imu_.clear();
    while (!imu_buffer_.empty() && imu_time < lidar_end_time_) {
        imu_time = imu_buffer_.front().timestamp;
        if (imu_time > lidar_end_time_) break;
        measures_.imu_.push_back(imu_buffer_.front());
        imu_buffer_.pop_front();
    }
    if (measures_.imu_.size() < 3) {
        LOG(WARNING) << "Only " << measures_.imu_.size() << " IMU samples for this scan";
    }

    lidar_buffer_.pop_front();
    time_buffer_.pop_front();
    lidar_pushed_ = false;
    return true;
}

/// World-frame points of a LiDAR-frame scan for the map update.
std::vector<MapPoint> LaserMappingCore::ScanToWorldMapPoints(const PointCloudXYZI& scan_body) const {
    std::vector<MapPoint> map_points;
    map_points.reserve(scan_body.size());
    for (size_t i = 0; i < scan_body.size(); i++) {
        PointType point_world;
        PointBodyToWorld(scan_body.points[i], point_world);
        MapPoint map_point;
        map_point.point_world << point_world.x, point_world.y, point_world.z;
        map_points.push_back(map_point);
    }
    return map_points;
}

/// Map update with the scan of the last RunMappingOnce(); both clouds are in the LiDAR frame at the scan end.
void LaserMappingCore::VoxelMapIncremental() {
    TimeConsuming timer("VoxelMapIncremental");
    const PointCloudXYZI& scan = cfg_->voxel_full_scan_update ? *scan_undistort_ : *scan_down_body_;
    voxel_map_->updateVoxelMap(ScanToWorldMapPoints(scan));
    log_state_.setTime(LogTime::MAP_INCREMENT, timer.stop() * 1000);
}

int LaserMappingCore::RunMappingOnce(MeasureGroup group) {
    measures_ = std::move(group);
    lidar_end_time_ = measures_.lidar_end_time_;
    batches_ = weak_directions_ = 0;
    corr_pts_.clear();

    if (cfg_->gravity_align_en_) GravityAlignment();

    TimeConsuming total_timer("RunMappingOnce");
    TimeConsuming undistort_timer("Undistort");
    // Read before Process(): the scan that completes the IMU initialization is not undistorted either.
    const bool imu_initializing = p_imu_->get_init_state();
    p_imu_->Process(measures_, state_, scan_undistort_);
    log_state_.setTime(LogTime::UNDISTORT, undistort_timer.stop() * 1000);

    if (measures_.imu_.empty()) {
        LOG(WARNING) << "No IMU data for this scan, skipping it";
        return RET_NO_VALID_IMU;
    }
    if (imu_initializing) return RET_IMU_INITIALIZING;
    if (!state_.rot_end.allFinite() || !state_.pos_end.allFinite() ||
        !state_.vel_end.allFinite() || !state_.cov.allFinite())
        throw std::runtime_error("DALIO 非有限预测状态");
    if (scan_undistort_->empty()) {
        LOG(WARNING) << "No points after undistortion, skipping the scan";
        return RET_NO_UNDISTORTED_POINTS;
    }
    state_propagated_ = state_;

    std::vector<int> indices;
    scan_undistort_->is_dense = false;  // removeNaNFromPointCloud() does not check clouds marked as dense
    pcl::removeNaNFromPointCloud(*scan_undistort_, *scan_undistort_, indices);

    // The first scan initializes the map with all undistorted points.
    if (flg_first_scan_) {
        voxel_map_->buildVoxelMap(ScanToWorldMapPoints(*scan_undistort_));
        flg_first_scan_ = false;
        LOG(INFO) << "Map initialized with " << scan_undistort_->size() << " points";
        return RET_FIRST_SCAN;
    }

    TimeConsuming downsample_timer("Downsample");
    voxel_scan_.setInputCloud(scan_undistort_);
    voxel_scan_.filter(*scan_down_body_);
    log_state_.setTime(LogTime::DOWNSAMPLE, downsample_timer.stop() * 1000);
    const int num_down = scan_down_body_->size();
    if (num_down > kDenseScanPoints) {
        count_down_sample_point_enough_++;
    } else {
        count_down_sample_point_enough_ = 0;
    }
    if (num_down < kMinDownsampledPoints) {
        LOG(WARNING) << "Too few points after downsampling (" << scan_undistort_->size() << " -> " << num_down
                     << "), skipping the scan";
        return RET_NO_DOWNSAMPLED_POINTS;
    }

    TimeConsuming select_timer("PointSelection");
    const bool has_correspondences = PointSelectionEvaluation();
    log_state_.setTime(LogTime::POINT_SELECT, select_timer.stop() * 1000);
    // 抑制全部方向时仅剩 IMU 预测，不能把它当成新的有效激光观测。
    if (cfg_->degradation_inhibition && weak_directions_ == 6) return RET_NO_EFFECTIVE_POINTS;
    if (!has_correspondences) {
        LOG(WARNING) << "No plane correspondences in the first batch, skipping the state update";
        return RET_NO_EFFECTIVE_POINTS;
    }

    TimeConsuming update_timer("StateUpdate");
    StateUpdate();
    if (corr_pts_.size() < options::NUM_MATCH_POINTS) {
        state_ = state_propagated_;
        return RET_NO_EFFECTIVE_POINTS;
    }
    state_.timestamp = lidar_end_time_;
    // Angular rate at the scan end: the last IMU sample of the scan, corrected with the updated bias.
    update_gyr_ = measures_.imu_.back().gyro - state_.bias_g;
    HandOverToPropagation();
    log_state_.setTime(LogTime::SCAN_MATCH, update_timer.stop() * 1000);
    log_state_.setTime(LogTime::TOTAL_IN_SERIAL, total_timer.stop() * 1000);
    frame_num_++;

    VLOG(1) << "Scan: " << scan_undistort_->size() << " points, " << num_down << " downsampled, "
              << scan_down_body_selected_->size() << " selected, " << corr_pts_.size() << " matched";
    return RET_SUCCESS;
}

bool LaserMappingCore::RunImuPropOnce() {
    std::lock_guard<std::mutex> lock(*buffer_mutex_);
    if (state_update_flg_) {
        // New ESKF state: restart from it at its scan end. The history before the scan end is not needed anymore.
        state_update_flg_ = false;
        if (latest_ekf_time_ > last_timestamp_imu_) return false;  // state from before an IMU time jump
        prop_started_ = true;
        imu_propagate_ = latest_ekf_state_;
        imu_propagate_.timestamp = latest_ekf_time_;
        prop_gyr_ = latest_ekf_gyr_;
        while (!prop_imu_buffer_.empty() && prop_imu_buffer_.front().timestamp < latest_ekf_time_) {
            prop_imu_buffer_.pop_front();
        }
        if (!prop_imu_buffer_.empty() && prop_imu_buffer_.front().timestamp - latest_ekf_time_ > kMaxImuPropGap) {
            // The samples right after the scan end are gone (history bound exceeded): wait for the next state.
            prop_started_ = false;
            return false;
        }
    }
    if (!prop_started_) return false;

    // Integrate every buffered sample newer than the propagated state, in order.
    auto it = std::upper_bound(prop_imu_buffer_.begin(), prop_imu_buffer_.end(), imu_propagate_.timestamp,
                               [](double t, const CommonImu& imu) { return t < imu.timestamp; });
    for (; it != prop_imu_buffer_.end(); ++it) {
        PropagateImuOnce(imu_propagate_, it->timestamp - imu_propagate_.timestamp, it->acc, it->gyro);
        imu_propagate_.timestamp = it->timestamp;
        prop_gyr_ = it->gyro - imu_propagate_.bias_g;
    }
    // After a restart the samples up to the previous output are integrated again: only a newer sample is new.
    if (imu_propagate_.timestamp <= prop_output_time_) return false;
    prop_output_time_ = imu_propagate_.timestamp;
    return true;
}

void LaserMappingCore::GetImuPropPose(M4D& imu_state, V3D& imu_vel, double& timestamp) const {
    std::lock_guard<std::mutex> lock(*buffer_mutex_);
    StateToOutputFrame(imu_propagate_, prop_gyr_, imu_state, imu_vel);
    timestamp = imu_propagate_.timestamp;
}

void LaserMappingCore::GetImuUpdatePose(M4D& imu_state, V3D& imu_vel, double& timestamp) const {
    StateToOutputFrame(state_, update_gyr_, imu_state, imu_vel);
    timestamp = state_.timestamp;
}

void LaserMappingCore::SetNewestImu(const CommonImu& imu_in) {
    if (imu_in.timestamp < last_timestamp_imu_) {
        // IMU time jumped backwards: drop the propagation history and restart at the next ESKF state.
        prop_imu_buffer_.clear();
        state_update_flg_ = false;
        prop_started_ = false;
        prop_output_time_ = 0.0;
    }
    last_timestamp_imu_ = imu_in.timestamp;
    if (!cfg_->imu_prop_enable_) return;

    prop_imu_buffer_.push_back(imu_in);
    // Each ESKF state trims the history (RunImuPropOnce()); bound it in case no state arrives.
    while (prop_imu_buffer_.front().timestamp < imu_in.timestamp - kMaxImuPropHistory) {
        LOG_EVERY_N(WARNING, 1000) << "IMU-rate propagation: no ESKF state for more than " << kMaxImuPropHistory
                                   << " s";
        prop_imu_buffer_.pop_front();
    }
}

/**
 * Published pose O_T_B = O_T_W W_T_I I_T_B of state @p s and the linear velocity of its origin, expressed in the
 * output world frame O (not in B). The B origin is c = translation of I_T_B in the IMU frame, so its output
 * position is O_T_W (pos + rot c); with d(rot)/dt = rot [w]x, w = @p gyr the bias-corrected angular rate in the
 * IMU frame, its velocity is O_R_W (vel + rot [w]x c).
 */
void LaserMappingCore::StateToOutputFrame(const StatesGroup& s, const V3D& gyr, M4D& pose, V3D& vel) const {
    M4D W_T_I = M4D::Identity();
    W_T_I.block<3, 3>(0, 0) = s.rot_end;
    W_T_I.block<3, 1>(0, 3) = s.pos_end;
    pose = out_.O_T_W * W_T_I * out_.I_T_B;

    const V3D c = out_.I_T_B.block<3, 1>(0, 3);
    M3D omg_hat;
    omg_hat << SKEW_SYM_MATRIX(gyr);
    vel = out_.O_T_W.block<3, 3>(0, 0) * (s.vel_end + s.rot_end * omg_hat * c);
}

/// Forward propagation of the IMU kinematics by one sample, without covariance.
void LaserMappingCore::PropagateImuOnce(StatesGroup& prop_state, double dt, V3D acc, V3D gyr) const {
    acc = acc * G_m_s2 / prop_acc_norm_ - prop_state.bias_a;
    gyr -= prop_state.bias_g;
    prop_state.rot_end = prop_state.rot_end * Exp(gyr, dt);
    V3D acc_world = prop_state.rot_end * acc + prop_state.gravity;
    prop_state.pos_end = prop_state.pos_end + prop_state.vel_end * dt + 0.5 * acc_world * dt * dt;
    prop_state.vel_end = prop_state.vel_end + acc_world * dt;
}

void LaserMappingCore::GetWorldFramePoint(PointCloudXYZI::Ptr& cloud_world) const {
    cloud_world.reset(new PointCloudXYZI());
    pcl::transformPointCloud(cfg_->dense_publish_en ? *scan_undistort_ : *scan_down_body_, *cloud_world,
                             LidarToOutputWorld());
}

void LaserMappingCore::GetBodyFramePoint(PointCloudXYZI::Ptr& cloud_body) const {
    const M4D B_T_L = T_inverse(out_.I_T_B) * LidarToImu();
    pcl::transformPointCloud(*scan_undistort_, *cloud_body, B_T_L);
}

void LaserMappingCore::GetWorldFrameEffectPoint(PointCloudXYZI::Ptr& cloud_effect) const {
    const M4D O_T_L = LidarToOutputWorld();
    cloud_effect->resize(corr_pts_.size());
    for (size_t i = 0; i < corr_pts_.size(); i++) {
        const V3D p_out = O_T_L.block<3, 3>(0, 0) * corr_pts_[i].head<3>() + O_T_L.block<3, 1>(0, 3);
        PointType& po = cloud_effect->points[i];
        po.x = p_out(0);
        po.y = p_out(1);
        po.z = p_out(2);
        po.intensity = std::abs(po.z);
    }
}

void LaserMappingCore::GetVoxelMapPoint(PointCloudXYZI::Ptr& cloud_show) const {
    PointCloudXYZI anchors;
    voxel_map_->collectAnchorPoints(anchors);
    pcl::transformPointCloud(anchors, *cloud_show, out_.O_T_W);
}

/// LiDAR frame -> world frame with the current state.
void LaserMappingCore::PointBodyToWorld(const PointType& pi, PointType& po) const {
    V3D p_body(pi.x, pi.y, pi.z);
    V3D p_global(state_.rot_end * (cfg_->offset_R_L_I_ * p_body + cfg_->offset_T_L_I_) + state_.pos_end);

    po.x = p_global(0);
    po.y = p_global(1);
    po.z = p_global(2);
    po.normal_x = pi.normal_x;
    po.normal_y = pi.normal_y;
    po.normal_z = pi.normal_z;
    po.intensity = pi.intensity;
    po.curvature = pi.curvature;
}

/// I_T_L: LiDAR frame -> IMU frame.
M4D LaserMappingCore::LidarToImu() const {
    M4D I_T_L = M4D::Identity();
    I_T_L.block<3, 3>(0, 0) = cfg_->offset_R_L_I_;
    I_T_L.block<3, 1>(0, 3) = cfg_->offset_T_L_I_;
    return I_T_L;
}

/// O_T_L = O_T_W W_T_I I_T_L: LiDAR frame -> output world frame at the current state.
M4D LaserMappingCore::LidarToOutputWorld() const {
    M4D W_T_I = M4D::Identity();
    W_T_I.block<3, 3>(0, 0) = state_.rot_end;
    W_T_I.block<3, 1>(0, 3) = state_.pos_end;
    return out_.O_T_W * W_T_I * LidarToImu();
}

}  // namespace dalio
