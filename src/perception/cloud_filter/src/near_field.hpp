#pragma once

#include "support_window.hpp"

#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace cloud_filter {
inline uint64_t voxel_key(const Vec& point, float voxel) {
    // 每轴 21 位。传感器量程不超过 1000 m，最小体素 0.005 m。
    const auto axis = [voxel](float v) {
        return static_cast<uint64_t>(static_cast<int>(std::floor(v / voxel)) + (1 << 20));
    };
    return (axis(point.x()) << 42) | (axis(point.y()) << 21) | axis(point.z());
}

// 低物体可能在进入 1.4 m 近场之前就消失在下视盲区。只保存实测体素，
// 使用 odom 坐标重投影。已重新进入视场的旧点到期后移除，盲区内不靠超时清障。
class NearField {
public:
    explicit NearField(float voxel) : voxel_(voxel) {}

    void clear() {
        low_.clear();
        points_.clear();
        occupied_.clear();
    }

    void begin(const SupportWindow::Transform& pose, int64_t end, const Eigen::Matrix3f& rotation,
               const Vec& sensor, float lidar_height) {
        end_ = end;
        pose_ = pose.cast<float>();
        sensor_ = sensor;
        sensor_from_body_ = rotation.transpose();
        height_ = lidar_height;
        range_ = std::max(kNear, height_ / kDown + 0.25f);
        points_.clear();
        occupied_.clear();
    }

    bool add(const Vec& point, float height) {
        const float r2 = point.head<2>().squaredNorm();
        if (r2 <= kNear * kNear) insert(point);
        if (height > height_ || r2 > range_ * range_) return true;
        const Vec world = pose_ * point;
        const auto key = voxel_key(world, voxel_);
        if (low_.size() >= 65536 && !low_.count(key)) return false;
        // 视场边缘偶尔有略低于标称角度的回波。以实测位置为基准，静止时不永久保留噪点。
        low_[key] = {world, end_, std::min(0.f, edge(point))};
        return true;
    }

    const std::vector<Vec>& finish() {
        measured_ = points_.size();
        const auto inverse = pose_.inverse();
        for (auto it = low_.begin(); it != low_.end();) {
            const auto& observation = it->second;
            const Vec point = inverse * observation.world;
            const float r2 = point.head<2>().squaredNorm();
            const bool blind = edge(point) < observation.edge - 0.0001f;
            if (r2 > range_ * range_ || (!blind && end_ - observation.ns > 300000000LL)) {
                it = low_.erase(it);
                continue;
            }
            if (observation.ns != end_ && r2 <= kNear * kNear) insert(point);
            ++it;
        }
        return points_;
    }

    size_t measured() const { return measured_; }
    size_t cached() const { return low_.size(); }

private:
    static constexpr float kNear = 1.4f;
    static constexpr float kDown = 0.12278456f;  // tan(7°)
    struct Observation {
        Vec world;
        int64_t ns;
        float edge;
    };
    float edge(const Vec& point) const {
        const Vec ray = sensor_from_body_ * (point - sensor_);
        return ray.z() + kDown * ray.head<2>().norm();
    }
    void insert(const Vec& point) {
        if (occupied_.insert(voxel_key(point, voxel_)).second) points_.push_back(point);
    }

    const float voxel_;
    int64_t end_ = 0;
    float height_ = 0, range_ = 0;
    Eigen::Isometry3f pose_;
    Eigen::Matrix3f sensor_from_body_;
    Vec sensor_;
    std::unordered_map<uint64_t, Observation> low_;
    std::vector<Vec> points_;
    std::unordered_set<uint64_t> occupied_;
    size_t measured_ = 0;
};
}  // namespace cloud_filter
