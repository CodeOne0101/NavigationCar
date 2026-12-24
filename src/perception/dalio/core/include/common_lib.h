#ifndef DALIO_COMMON_LIB_H
#define DALIO_COMMON_LIB_H

#include <glog/logging.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <deque>
#include <string>
#include <vector>

#include "options.h"
#include "scope_timer.hpp"
#include "so3_math.h"

typedef pcl::PointXYZINormal PointType;  // curvature holds the point time offset in the scan [ms]
typedef pcl::PointCloud<PointType> PointCloudXYZI;

#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]

namespace common {

constexpr double G_m_s2 = 9.81;  // gravity magnitude [m/s^2]

template <typename S>
inline Eigen::Matrix<S, 3, 1> VecFromArray(const std::vector<double> &v) {
    return Eigen::Matrix<S, 3, 1>(v[0], v[1], v[2]);
}

/// 3x3 matrix from 9 values in row-major order.
template <typename S>
inline Eigen::Matrix<S, 3, 3> MatFromArray(const std::vector<double> &v) {
    Eigen::Matrix<S, 3, 3> m;
    m << v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8];
    return m;
}

/// Path of a file in the package's Log/ directory.
inline std::string DEBUG_FILE_DIR(const std::string &name) { return std::string(ROOT_DIR) + "Log/" + name; }

using V3D = Eigen::Vector3d;
using V4D = Eigen::Vector4d;
using M3D = Eigen::Matrix3d;
using M4D = Eigen::Matrix4d;
using VV3D = std::vector<V3D, Eigen::aligned_allocator<V3D>>;
using VV4D = std::vector<V4D, Eigen::aligned_allocator<V4D>>;

enum class LidarType { AVIA = 1, VELO32, OUST64 };

const M3D Eye3d = M3D::Identity();
const V3D Zero3d(0, 0, 0);

/// Timestamped IMU sample.
struct CommonImu {
    double timestamp = 0.0;
    V3D acc = V3D::Zero();
    V3D gyro = V3D::Zero();

    CommonImu() = default;
    CommonImu(double t, const V3D &a, const V3D &g) : timestamp(t), acc(a), gyro(g) {}
};

/// One LiDAR scan together with the IMU samples that cover it.
struct MeasureGroup {
    double lidar_beg_time_ = 0;
    double lidar_end_time_ = 0;
    PointCloudXYZI::Ptr lidar_{new PointCloudXYZI()};
    std::deque<CommonImu> imu_;
};

/// ESKF state on SO(3) x R^15 at the end of the current scan, with its error-state covariance.
struct StatesGroup {
    StatesGroup() {
        cov = Eigen::MatrixXd::Identity(options::DIM_STATE, options::DIM_STATE);
        cov.block<3, 3>(6, 6) = M3D::Identity() * 5;
        cov.block<9, 9>(9, 9) = Eigen::Matrix<double, 9, 9>::Identity() * 0.00001;
    }

    /// Boxplus: applies the error-state increment dx = [rot, pos, vel, bg, ba, g].
    StatesGroup &operator+=(const Eigen::Matrix<double, options::DIM_STATE, 1> &dx) {
        rot_end = rot_end * Exp(dx(0, 0), dx(1, 0), dx(2, 0));
        pos_end += dx.block<3, 1>(3, 0);
        vel_end += dx.block<3, 1>(6, 0);
        bias_g += dx.block<3, 1>(9, 0);
        bias_a += dx.block<3, 1>(12, 0);
        gravity += dx.block<3, 1>(15, 0);
        return *this;
    }

    /// Boxminus: error-state difference (*this) - b.
    Eigen::Matrix<double, options::DIM_STATE, 1> operator-(const StatesGroup &b) const {
        Eigen::Matrix<double, options::DIM_STATE, 1> a;
        M3D rotd(b.rot_end.transpose() * rot_end);
        a.block<3, 1>(0, 0) = Log(rotd);
        a.block<3, 1>(3, 0) = pos_end - b.pos_end;
        a.block<3, 1>(6, 0) = vel_end - b.vel_end;
        a.block<3, 1>(9, 0) = bias_g - b.bias_g;
        a.block<3, 1>(12, 0) = bias_a - b.bias_a;
        a.block<3, 1>(15, 0) = gravity - b.gravity;
        return a;
    }

    M3D rot_end = M3D::Identity();  // attitude (world frame)
    V3D pos_end = V3D::Zero();      // position (world frame)
    V3D vel_end = V3D::Zero();      // velocity (world frame)
    V3D bias_g = V3D::Zero();       // gyroscope bias
    V3D bias_a = V3D::Zero();       // accelerometer bias
    V3D gravity = V3D(0, 0, -9.805);
    Eigen::MatrixXd cov;  // DIM_STATE x DIM_STATE error-state covariance
    double timestamp = 0.0;
};

/// Inverse of a rigid transform.
inline M4D T_inverse(const M4D &T) {
    M4D T_out = M4D::Identity();
    T_out.col(3).head(3) = -T.block<3, 3>(0, 0).transpose() * T.col(3).head(3);
    T_out.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
    return T_out;
}

/**
 * Fits a plane n^T p + d = 0 (|n| = 1) to the points by solving [x y z] * (n / d) = -1 in the least-squares sense.
 * @param pca_result [n; d]
 * @param threshold maximum point-to-plane distance of every point for the fit to be accepted
 * @return false if there are too few points or the points are not planar
 */
template <typename T>
inline bool esti_plane(Eigen::Matrix<T, 4, 1> &pca_result, const VV3D &point, const T &threshold = 0.1) {
    if (point.size() < options::MIN_NUM_MATCH_POINTS) {
        return false;
    }

    Eigen::Matrix<T, 3, 1> normvec;
    if (point.size() == options::NUM_MATCH_POINTS) {
        Eigen::Matrix<T, options::NUM_MATCH_POINTS, 3> A;
        Eigen::Matrix<T, options::NUM_MATCH_POINTS, 1> b;
        b.setOnes();
        b *= -1.0;
        for (int j = 0; j < options::NUM_MATCH_POINTS; j++) {
            A(j, 0) = point[j].x();
            A(j, 1) = point[j].y();
            A(j, 2) = point[j].z();
        }
        normvec = A.colPivHouseholderQr().solve(b);
    } else {
        Eigen::MatrixXd A(point.size(), 3);
        Eigen::VectorXd b(point.size());
        b.setOnes();
        b *= -1.0;
        for (size_t j = 0; j < point.size(); j++) {
            A(j, 0) = point[j].x();
            A(j, 1) = point[j].y();
            A(j, 2) = point[j].z();
        }
        Eigen::VectorXd n = A.colPivHouseholderQr().solve(b);
        normvec(0) = n(0);
        normvec(1) = n(1);
        normvec(2) = n(2);
    }

    T n = normvec.norm();
    pca_result(0) = normvec(0) / n;
    pca_result(1) = normvec(1) / n;
    pca_result(2) = normvec(2) / n;
    pca_result(3) = 1.0 / n;

    for (const auto &p : point) {
        Eigen::Matrix<T, 4, 1> temp;
        temp << p.x(), p.y(), p.z(), 1.0;
        if (std::fabs(pca_result.dot(temp)) > threshold) {
            return false;
        }
    }
    return true;
}

}  // namespace common

#endif  // DALIO_COMMON_LIB_H
