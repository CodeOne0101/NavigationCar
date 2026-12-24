#include "dalio.hpp"

#include "laser_mapping_core.hpp"
#include "ret_code.hpp"

#include <cmath>
#include <cstring>

namespace dalio {
Frontend::Frontend(std::shared_ptr<LaserMappingConfig> config)
    : config_(std::move(config)), core_(std::make_unique<LaserMappingCore>(config_, std::make_shared<std::mutex>()))
{}

Frontend::~Frontend() = default;

bool Frontend::stationary(std::deque<Sample>& samples)
{
    // 核心一旦开始累计就不会丢弃动态样本，先在外部验证整个初始化窗口。
    constexpr size_t count = 200;
    for (const auto& sample : samples) {
        if (sample.gyro.norm() > 0.1 || std::abs(sample.acc.norm() - 9.81) > 2.0) {
            window_.clear();
            continue;
        }
        window_.push_back(sample);
        if (window_.size() > count) window_.pop_front();
    }
    if (window_.size() < count || window_.back().ns - window_.front().ns < 80000000) return false;

    Eigen::Vector3d acc = Eigen::Vector3d::Zero(), gyro = Eigen::Vector3d::Zero();
    Eigen::Vector3d drift = Eigen::Vector3d::Zero();
    double acc_energy = 0, gyro_energy = 0;
    for (size_t i = 0; i < count; ++i) {
        const auto& sample = window_[i];
        acc += sample.acc;
        gyro += sample.gyro;
        drift += (i < count / 2 ? -1.0 : 1.0) * sample.acc;
        gyro_energy += sample.gyro.squaredNorm();
        acc_energy += sample.acc.squaredNorm();
    }
    acc /= count;
    if (std::abs(acc.norm() - 9.81) > 0.5 || acc_energy / count - acc.squaredNorm() > 4.0 ||
        drift.norm() * 2 / count > 0.5 || gyro.norm() / count > 0.02 || gyro_energy / count > 0.03 * 0.03)
        return false;
    samples = std::move(window_);
    return true;
}

Frontend::Result Frontend::update(Scan scan, std::deque<Sample> samples, Odometry& odom)
{
    metrics_ = {};
    metrics_.input = scan.points->size();
    if (!epoch_ns_) {
        if (!stationary(samples)) return Result::Initializing;
        epoch_ns_ = samples.front().ns;
    }
    // 整数纳秒先减共同起点，浮点秒只用于核心内部的积分。
    MeasureGroup group;
    group.lidar_beg_time_ = (scan.start_ns - epoch_ns_) * 1e-9;
    group.lidar_end_time_ = (scan.end_ns - epoch_ns_) * 1e-9;
    group.lidar_ = std::move(scan.points);
    for (const auto& s : samples)
        group.imu_.emplace_back((s.ns - epoch_ns_) * 1e-9, s.acc, s.gyro);

    const int result = core_->RunMappingOnce(std::move(group));
    if (result == RET_IMU_INITIALIZING) return Result::Initializing;
    if (result == RET_FIRST_SCAN) return Result::FirstScan;
    metrics_.filtered = core_->filtered();
    metrics_.batches = core_->batches();
    metrics_.selected = metrics_.batches ? core_->selected() : 0;
    metrics_.weak_directions = core_->weak_directions();
    metrics_.matches = core_->matches();
    if (result != RET_SUCCESS) return Result::NoMatch;
    if (!pose(samples.back().gyro, odom)) return Result::Invalid;
    core_->VoxelMapIncremental();
    const auto& times = core_->accessLogState();
    metrics_.match_ms = times.getTime(LogTime::POINT_SELECT) + times.getTime(LogTime::SCAN_MATCH);
    metrics_.map_ms = times.getTime(LogTime::MAP_INCREMENT);
    return Result::Tracking;
}

bool Frontend::pose(const Eigen::Vector3d& gyro, Odometry& odom) const
{
    const auto& state = core_->state();
    Eigen::Matrix4d transform;
    Eigen::Vector3d velocity;
    double timestamp;
    core_->GetImuUpdatePose(transform, velocity, timestamp);
    const Eigen::Matrix3d base_from_imu = config_->PX4_T_I_.topLeftCorner<3, 3>();
    const Eigen::Matrix3d odom_from_base = transform.topLeftCorner<3, 3>();
    // DALIO 已将速度换到机体原点，只需从世界系旋转到机体系。
    const Eigen::Vector3d linear = odom_from_base.transpose() * velocity;
    const Eigen::Vector3d angular = base_from_imu * (gyro - state.bias_g);
    const Eigen::Quaterniond q(odom_from_base);
    if (!transform.allFinite() || !linear.allFinite() || !angular.allFinite() ||
        !state.cov.allFinite() || !state.bias_a.allFinite() || !state.gravity.allFinite() ||
        !q.coeffs().allFinite() || std::abs(q.norm() - 1) > 1e-4) return false;

    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    auto& pose = odom.pose.pose;
    pose.position.x = transform(0, 3);
    pose.position.y = transform(1, 3);
    pose.position.z = transform(2, 3);
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    auto& twist = odom.twist.twist;
    twist.linear.x = linear.x();
    twist.linear.y = linear.y();
    twist.linear.z = linear.z();
    twist.angular.x = angular.x();
    twist.angular.y = angular.y();
    twist.angular.z = angular.z();

    // DALIO 状态为 [IMU 局部旋转, 内部世界系位置]，ROS 要求 [位置, 固定轴旋转]。
    const Eigen::Matrix3d odom_from_imu = odom_from_base * base_from_imu;
    const Eigen::Vector3d base_in_imu = -base_from_imu.transpose() * config_->PX4_T_I_.topRightCorner<3, 1>();
    Eigen::Matrix<double, 6, 6> jac = Eigen::Matrix<double, 6, 6>::Zero();
    jac.topLeftCorner<3, 3>() = -odom_from_imu * common::SKEW_SYM_MATRIX(base_in_imu);
    jac.topRightCorner<3, 3>() = odom_from_imu * state.rot_end.transpose();
    jac.bottomLeftCorner<3, 3>() = odom_from_imu;
    Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> cov(odom.pose.covariance.data());
    cov = jac * state.cov.topLeftCorner<6, 6>() * jac.transpose();
    return cov.allFinite();
}

Cloud::UniquePtr Frontend::cloud(Frame frame) const
{
    // 机体云和内点云接口直接写调用方提供的容器。
    auto points = std::make_shared<PointCloudXYZI>();
    if (frame == Frame::Body) core_->GetBodyFramePoint(points);
    else if (frame == Frame::World) core_->GetWorldFramePoint(points);
    else core_->GetWorldFrameEffectPoint(points);

    auto msg = std::make_unique<Cloud>();
    msg->header.frame_id = frame == Frame::Body ? "base_link" : "odom";
    msg->height = 1;
    msg->width = points->size();
    msg->is_dense = true;
    for (const char* name : {"x", "y", "z", "intensity"}) {
        auto& field = msg->fields.emplace_back();
        field.name = name;
        field.count = 1;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.offset = msg->point_step;
        msg->point_step += sizeof(float);
    }
    msg->row_step = msg->width * msg->point_step;
    msg->data.resize(msg->row_step);
    for (size_t i = 0; i < points->size(); ++i) {
        const auto& p = points->points[i];
        const float values[] = {p.x, p.y, p.z, p.intensity};
        std::memcpy(msg->data.data() + i * msg->point_step, values, sizeof(values));
    }
    return msg;
}
}  // namespace dalio
