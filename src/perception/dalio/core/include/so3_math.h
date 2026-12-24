#ifndef DALIO_SO3_MATH_H
#define DALIO_SO3_MATH_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>

namespace common {

/// Skew-symmetric (cross-product) matrix of v.
template <typename T>
inline Eigen::Matrix<T, 3, 3> SKEW_SYM_MATRIX(const Eigen::Matrix<T, 3, 1> &v) {
    Eigen::Matrix<T, 3, 3> m;
    m << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
    return m;
}

/// SO(3) exponential of the rotation vector ang_vel * dt (Rodrigues' formula).
template <typename T, typename Ts>
Eigen::Matrix<T, 3, 3> Exp(const Eigen::Matrix<T, 3, 1> &ang_vel, const Ts &dt) {
    T ang_vel_norm = ang_vel.norm();
    Eigen::Matrix<T, 3, 3> Eye3 = Eigen::Matrix<T, 3, 3>::Identity();
    if (ang_vel_norm > 0.0000001) {
        Eigen::Matrix<T, 3, 1> r_axis = ang_vel / ang_vel_norm;
        Eigen::Matrix<T, 3, 3> K = SKEW_SYM_MATRIX(r_axis);
        T r_ang = ang_vel_norm * dt;
        return Eye3 + std::sin(r_ang) * K + (1.0 - std::cos(r_ang)) * K * K;
    }
    return Eye3;
}

/// SO(3) exponential of the rotation vector (v1, v2, v3) (Rodrigues' formula).
template <typename T>
Eigen::Matrix<T, 3, 3> Exp(const T &v1, const T &v2, const T &v3) {
    T norm = std::sqrt(v1 * v1 + v2 * v2 + v3 * v3);
    Eigen::Matrix<T, 3, 3> Eye3 = Eigen::Matrix<T, 3, 3>::Identity();
    if (norm > 0.00001) {
        Eigen::Matrix<T, 3, 1> r_axis(v1 / norm, v2 / norm, v3 / norm);
        Eigen::Matrix<T, 3, 3> K = SKEW_SYM_MATRIX(r_axis);
        return Eye3 + std::sin(norm) * K + (1.0 - std::cos(norm)) * K * K;
    }
    return Eye3;
}

/// SO(3) logarithm: rotation vector of R.
template <typename T>
Eigen::Matrix<T, 3, 1> Log(const Eigen::Matrix<T, 3, 3> &R) {
    T theta = (R.trace() > 3.0 - 1e-6) ? 0.0 : std::acos(0.5 * (R.trace() - 1));
    Eigen::Matrix<T, 3, 1> K(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
    return (std::abs(theta) < 0.001) ? (0.5 * K) : (0.5 * theta / std::sin(theta) * K);
}

/// Roll, pitch, yaw [rad] of a rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll).
template <typename T>
Eigen::Matrix<T, 3, 1> RotMtoEuler(const Eigen::Matrix<T, 3, 3> &rot) {
    T sy = std::sqrt(rot(0, 0) * rot(0, 0) + rot(1, 0) * rot(1, 0));
    bool singular = sy < 1e-6;
    T x, y, z;
    if (!singular) {
        x = std::atan2(rot(2, 1), rot(2, 2));
        y = std::atan2(-rot(2, 0), sy);
        z = std::atan2(rot(1, 0), rot(0, 0));
    } else {
        x = std::atan2(-rot(1, 2), rot(1, 1));
        y = std::atan2(-rot(2, 0), sy);
        z = 0;
    }
    return Eigen::Matrix<T, 3, 1>(x, y, z);
}

/// Rotation matrix Rz(theta(2)) * Ry(theta(1)) * Rx(theta(0)) from roll, pitch, yaw [rad].
template <typename T>
Eigen::Matrix<T, 3, 3> EulerToRotM(const Eigen::Matrix<T, 3, 1> &theta) {
    Eigen::Matrix<T, 3, 3> R_x = Eigen::AngleAxis<T>(theta(0), Eigen::Matrix<T, 3, 1>(1, 0, 0)).toRotationMatrix();
    Eigen::Matrix<T, 3, 3> R_y = Eigen::AngleAxis<T>(theta(1), Eigen::Matrix<T, 3, 1>(0, 1, 0)).toRotationMatrix();
    Eigen::Matrix<T, 3, 3> R_z = Eigen::AngleAxis<T>(theta(2), Eigen::Matrix<T, 3, 1>(0, 0, 1)).toRotationMatrix();
    return R_z * R_y * R_x;
}

}  // namespace common

#endif  // DALIO_SO3_MATH_H
