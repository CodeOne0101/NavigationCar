#pragma once

#include "ground.hpp"

#include <deque>

namespace cloud_filter {
// 共用扫描末点的位姿及帧内插值。地面支撑和近场障碍有各自独立的保留期限。
class SupportWindow {
public:
    using Transform = Eigen::Isometry3d;

    explicit SupportWindow(double hold) : limit_ns_(std::llround(hold * 1e9)) {}

    void clear() {
        poses_.clear();
        scans_.clear();
    }

    void clear_scans() { scans_.clear(); }

    bool pose(int64_t stamp, const Transform& pose) {
        bool continuous = true;
        if (!poses_.empty()) {
            const auto& last = poses_.back();
            if (stamp == last.ns) return true;
            if (stamp < last.ns || stamp - last.ns > 200000000 ||
                (pose.translation() - last.value.translation()).norm() > 0.5 ||
                Eigen::AngleAxisd(last.value.linear().transpose() * pose.linear()).angle() > 0.30) {
                clear();
                continuous = false;
            }
        }
        poses_.push_back({stamp, pose});
        // 两份历史帧、当前帧和最早帧之前的两个端点。MID360 相邻扫描实测会重叠约 0.24 ms。
        if (poses_.size() > 5) poses_.pop_front();
        return continuous;
    }

    const Transform& latest() const { return poses_.back().value; }

    // 使用扫描前后的里程计对每个采样插值，禁止向未覆盖的时段外推。
    bool compensate(const Vec& point, int64_t sample, int64_t end, Vec& out) const {
        const auto* paired = find(end);
        if (sample > end || !paired) return false;
        if (sample == end) {
            out = point;
            return true;
        }
        // 当前帧开头的采样可能早于上一帧末点，按各点的实际时刻寻找左右端点。
        const Pose* right = paired;
        const Pose* left = nullptr;
        for (auto it = poses_.rbegin(); it != poses_.rend(); ++it) {
            if (it->ns >= end) continue;
            if (it->ns <= sample) {
                left = &*it;
                break;
            }
            right = &*it;
        }
        if (!left) return false;
        const double fraction = double(sample - left->ns) / (right->ns - left->ns);
        const Eigen::Quaterniond q(left->value.linear()), r(right->value.linear());
        const Eigen::Vector3d p = q.slerp(fraction, r) * point.cast<double>() +
            (1 - fraction) * left->value.translation() + fraction * right->value.translation();
        out = (paired->value.inverse() * p).cast<float>();
        return true;
    }

    void remember(const Ground& ground, int64_t start, int64_t end) {
        if (poses_.empty()) return;
        if (scans_.size() == 2) scans_.pop_front();
        auto& scan = scans_.emplace_back();
        scan.start = start;
        scan.end = end;
        ground.collect(scan.observations);
    }

    bool can_check(int64_t end) const {
        return !scans_.empty() && scans_.back().end < end && end - scans_.back().end <= limit_ns_ &&
               find(scans_.back().end) && poses_.back().ns <= end;
    }

    bool matched(int64_t end) const { return !poses_.empty() && poses_.back().ns == end; }

    bool recheck(Ground& ground, int64_t start, int64_t end) const {
        if (!can_check(end) || !matched(end)) return false;
        const auto inverse = poses_.back().value.inverse();
        for (auto it = scans_.rbegin(); it != scans_.rend(); ++it) {
            const auto* last = find(it->end);
            if (!last || end - it->end > limit_ns_) continue;
            const auto delta = inverse * last->value;
            for (const auto& obs : it->observations) {
                const int64_t sample = it->start + obs.offset_ns;
                Vec point;
                if (end - sample <= limit_ns_ && compensate(obs.point, sample, it->end, point)) {
                    ground.support((delta * point.cast<double>()).cast<float>());
                }
            }
        }
        return ground.recheck(start);
    }

private:
    struct Pose {
        int64_t ns;
        Transform value;
    };
    struct Scan {
        int64_t start, end;
        std::vector<Ground::Observation> observations;
    };

    const Pose* find(int64_t stamp) const {
        for (const auto& pose : poses_) if (pose.ns == stamp) return &pose;
        return nullptr;
    }

    int64_t limit_ns_;
    std::deque<Pose> poses_;
    std::deque<Scan> scans_;
};
}  // namespace cloud_filter
