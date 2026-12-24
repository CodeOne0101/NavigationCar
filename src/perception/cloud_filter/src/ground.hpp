#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>

namespace cloud_filter {
using Vec = Eigen::Vector3f;

// 平整室内地面。用重力对齐的里程计提供竖直方向，车体运动中心离地高度由标定给出。
// 平放的 MID-360 在 40 cm 高度要到约 3.26 m 才能看到地面。回波只做标定诊断。
class Ground {
public:
    explicit Ground(float base_height) : base_height_(base_height) {}

    void begin(const Eigen::Isometry3d& pose) {
        up_ = pose.linear().row(2).transpose().cast<float>();
        samples_ = 0;
    }

    float height(const Vec& point) {
        const float h = base_height_ + up_.dot(point);
        if (std::abs(h) <= 0.04f) ++samples_;
        return h;
    }

    float origin_z() const { return -base_height_ / up_.z(); }
    unsigned samples() const { return samples_; }

private:
    const float base_height_;
    Vec up_ = Vec::UnitZ();
    unsigned samples_ = 0;
};
}  // namespace cloud_filter
