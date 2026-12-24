#pragma once

#include "support_window.hpp"

#include <unordered_set>

namespace cloud_filter {
inline uint64_t voxel_key(const Vec& point, float voxel) {
    // 每轴 21 位。传感器量程不超过 1000 m，最小体素 0.005 m。
    const auto axis = [voxel](float v) {
        return static_cast<uint64_t>(static_cast<int>(std::floor(v / voxel)) + (1 << 20));
    };
    return (axis(point.x()) << 42) | (axis(point.y()) << 21) | axis(point.z());
}

// 朝下安装的 MID360 在接近低杆时会失去回波。保存近期实际测量，在当前
// 扫描末点的 base_link 中重新去重。只补近场，不参与地面拟合和代价地图清空。
class NearField {
public:
    explicit NearField(float voxel) : voxel_(voxel) {}

    void clear() {
        previous_.clear();
        current_.low.clear();
        points_.clear();
        occupied_.clear();
    }

    void begin(const SupportWindow& window, int64_t start, int64_t end) {
        current_.start = start;
        current_.end = end;
        current_.pose = window.latest();
        current_.low.clear();
        points_.clear();
        occupied_.clear();
        while (!previous_.empty() && end - previous_.front().start > kRetention) previous_.pop_front();
    }

    bool add(const SupportWindow& window, const Vec& point, uint32_t offset, float height) {
        if (!near(point)) return true;
        Vec corrected;
        if (!window.compensate(point, current_.start + offset, current_.end, corrected)) return false;
        if (insert(corrected) && height <= 0.30f) {
            if (current_.low.size() >= kMaxLow) return false;
            current_.low.push_back(corrected);
        }
        return true;
    }

    const std::vector<Vec>& finish() {
        measured_ = points_.size();
        const auto inverse = current_.pose.inverse();
        for (auto it = previous_.rbegin(); it != previous_.rend(); ++it) {
            const Eigen::Isometry3f delta = (inverse * it->pose).cast<float>();
            for (const Vec& point : it->low) {
                const Vec projected = delta * point;
                if (near(projected)) insert(projected);
            }
        }
        // 只存本次实测值。历史重投影不能续期，帧数和每帧低点数都有硬上限。
        if (previous_.size() == kMaxFrames) previous_.pop_front();
        if (!current_.low.empty()) previous_.push_back(std::move(current_));
        return points_;
    }

    std::size_t measured() const { return measured_; }
    std::size_t frames() const { return previous_.size(); }

private:
    static constexpr int64_t kRetention = 300000000LL;
    static constexpr std::size_t kMaxFrames = 32;
    static constexpr std::size_t kMaxLow = 8192;
    struct Frame {
        int64_t start = 0, end = 0;
        SupportWindow::Transform pose = SupportWindow::Transform::Identity();
        std::vector<Vec> low;
    };
    static bool near(const Vec& p) { return p.head<2>().squaredNorm() <= 1.4f * 1.4f; }
    bool insert(const Vec& p) {
        if (!occupied_.insert(voxel_key(p, voxel_)).second) return false;
        points_.push_back(p);
        return true;
    }

    const float voxel_;
    std::deque<Frame> previous_;
    Frame current_;
    std::size_t measured_ = 0;
    std::vector<Vec> points_;
    std::unordered_set<uint64_t> occupied_;
};
}  // namespace cloud_filter
