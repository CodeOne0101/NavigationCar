#pragma once

#include "ground.hpp"
#include <deque>

namespace cloud_filter {
// DALIO 与点云使用同一个末点时刻。允许不同 ROS 话题前后到达，不外推缺失的位姿。
class SupportWindow {
public:
    using Transform = Eigen::Isometry3d;

    void clear() { poses_.clear(); }

    bool pose(int64_t stamp, const Transform& pose) {
        bool continuous = true;
        if (!poses_.empty()) {
            const auto& last = poses_.back();
            if (stamp == last.ns) return true;
            if (stamp < last.ns || stamp - last.ns > 250000000 ||
                (pose.translation() - last.value.translation()).norm() > 0.5 ||
                Eigen::AngleAxisd(last.value.linear().transpose() * pose.linear()).angle() > 0.30) {
                clear();
                continuous = false;
            }
        }
        poses_.push_back({stamp, pose, Eigen::Quaterniond(pose.linear())});
        // 扫描首点可能早于上帧末点，保留额外的插值端点。
        if (poses_.size() > 4) poses_.pop_front();
        return continuous;
    }

    const Transform& latest() const { return poses_.back().value; }
    bool matched(int64_t end) const { return !poses_.empty() && poses_.back().ns == end; }

    bool compensate(const Vec& point, int64_t sample, Vec& out) const {
        const auto& end = poses_.back();
        if (sample == end.ns) {
            out = point;
            return true;
        }
        for (size_t i = poses_.size() - 1; i > 0; --i) {
            const auto& a = poses_[i - 1];
            const auto& b = poses_[i];
            if (sample < a.ns || sample > b.ns) continue;
            const double t = double(sample - a.ns) / (b.ns - a.ns);
            const Eigen::Vector3d p = a.rotation.slerp(t, b.rotation) * point.cast<double>() +
                (1 - t) * a.value.translation() + t * b.value.translation();
            out = (end.value.inverse() * p).cast<float>();
            return true;
        }
        return false;
    }

private:
    struct Pose {
        int64_t ns;
        Transform value;
        Eigen::Quaterniond rotation;
    };
    std::deque<Pose> poses_;
};
}  // namespace cloud_filter
