#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

#include <nav2_costmap_2d/obstacle_layer.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace navigation {
using namespace nav2_costmap_2d;

// 仅用于 map 下的全局代价地图。顺序为底图、实测障碍、膨胀。
class ObservedLayer final : public ObstacleLayer {
public:
    void matchSize() override {
        ObstacleLayer::matchSize();
        clearHistory();
    }

    void reset() override {
        std::lock_guard<mutex_t> lock(*getMutex());
        ObstacleLayer::reset();
        clearHistory();
    }

    void updateBounds(double x, double y, double yaw, double* min_x, double* min_y,
                      double* max_x, double* max_y) override {
        std::lock_guard<mutex_t> lock(*getMutex());
        // 回环或重定位时，即使底图尺寸未变，旧射线也不能沿用到新的坐标系。
        try {
            const auto tf = tf_->lookupTransform(global_frame_, "odom", tf2::TimePointZero).transform;
            const bool rewind = clock_->now().nanoseconds() + kMaxAge < last_stamp_;
            if (rewind || (last_tf_ && jumped(*last_tf_, tf))) {
                if (rewind) last_stamp_ = 0;
                resetMaps();
                clearHistory();
                touch(origin_x_, origin_y_, min_x, min_y, max_x, max_y);
                touch(origin_x_ + size_x_ * resolution_, origin_y_ + size_y_ * resolution_,
                      min_x, min_y, max_x, max_y);
            }
            last_tf_ = tf;
            localized_ = true;
        } catch (const tf2::TransformException&) {
            // 暂停清障，保留上一次变换，以便恢复时检查是否发生了重定位。
            localized_ = false;
            ++scan_;
        }
        ObstacleLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
    }

    void updateCosts(Costmap2D& master, int x0, int y0, int x1, int y1) override {
        std::lock_guard<mutex_t> lock(*getMutex());
        if (!enabled_) return;
        auto* grid = master.getCharMap();
        for (int y = y0; y < y1; ++y) {
            for (int x = x0; x < x1; ++x) {
                const auto i = getIndex(x, y);
                auto& cell = history_[i];
                const bool mapped = grid[i] == LETHAL_OBSTACLE;
                // SLAM 新增的占用不能继承此前空地的计数。
                if (mapped != cell.mapped) {
                    cell.mapped = mapped;
                    cell.passes = 0;
                }
                // Nav2 先清射线，再写 hits 和 near。同帧命中始终优先。
                if (costmap_[i] == LETHAL_OBSTACLE) {
                    cell.live = true;
                    cell.passes = 0;
                }
                if (!mapped && !cell.live) continue;
                if (cell.passes >= kFrames && costmap_[i] == FREE_SPACE) {
                    grid[i] = FREE_SPACE;
                    cell.live = false;
                } else {
                    grid[i] = LETHAL_OBSTACLE;
                }
            }
        }
        ObstacleLayer::updateCosts(master, x0, y0, x1, y1);
    }

private:
    static constexpr unsigned kFrames = 3;
    static constexpr int64_t kMaxAge = 300000000;  // 观测有效期 300 ms
    struct Cell {
        uint32_t scan = 0;
        uint8_t passes = 0;
        bool mapped = false;
        bool live = false;
    };
    using Transform = geometry_msgs::msg::Transform;

    void clearHistory() {
        history_.assign(static_cast<size_t>(size_x_) * size_y_, Cell{});
        scan_ = 0;
    }

    bool jumped(const Transform& a, const Transform& b) const {
        const auto& p = a.rotation;
        const auto& q = b.rotation;
        return std::hypot(a.translation.x - b.translation.x, a.translation.y - b.translation.y)
                   > 2 * resolution_ ||
               std::abs(p.x*q.x + p.y*q.y + p.z*q.z + p.w*q.w) < std::cos(0.05 / 2);
    }

    void raytraceFreespace(const Observation& obs, double* min_x, double* min_y,
                           double* max_x, double* max_y) override {
        const auto& cloud = *obs.cloud_;
        const auto stamp = rclcpp::Time(cloud.header.stamp).nanoseconds();
        const auto age = clock_->now().nanoseconds() - stamp;
        if (!localized_ || stamp <= last_stamp_ || age < -30000000 || age > kMaxAge) return;
        unsigned sx, sy;
        const auto& o = obs.origin_;
        if (!worldToMap(o.x, o.y, sx, sy)) return;

        // Nav2 可能在多个更新周期重用同一帧。断流后重新计数。
        scan_ += stamp - last_stamp_ > kMaxAge ? 2 : 1;
        last_stamp_ = stamp;
        ObstacleLayer::raytraceFreespace(obs, min_x, min_y, max_x, max_y);
        sensor_msgs::PointCloud2ConstIterator<float> px(cloud, "x"), py(cloud, "y"), pz(cloud, "z");
        for (; px != px.end(); ++px, ++py, ++pz) {
            // 仰射、终点和遮挡后方不能作清障证据。只计有效射线真正穿过的格子。
            if (!std::isfinite(*pz) || *pz > o.z + resolution_) continue;
            const double dx = *px - o.x, dy = *py - o.y;
            const double distance = std::hypot(dx, dy);
            if (!std::isfinite(distance) || distance <= obs.raytrace_min_range_ + 1.5 * resolution_)
                continue;
            // 沿主轴在每列或每行的中线取样。先把两端取整会让斜射线落入相邻格。
            const bool along_x = std::abs(dx) >= std::abs(dy);
            const double delta = along_x ? dx : dy;
            const double offset = along_x ? origin_x_ + (sx + .5)*resolution_ - o.x
                                          : origin_y_ + (sy + .5)*resolution_ - o.y;
            const double step = resolution_ / std::abs(delta);
            const double end = std::min(obs.raytrace_max_range_, distance - 1.5*resolution_) / distance;
            for (double t = offset / delta; t <= end; t += step) {
                if (t*distance < obs.raytrace_min_range_) continue;
                unsigned x, y;
                if (!worldToMap(o.x + dx*t, o.y + dy*t, x, y)) break;
                const auto i = getIndex(x, y);
                auto& cell = history_[i];
                if ((!cell.mapped && !cell.live) || cell.scan == scan_ || cell.passes == kFrames)
                    continue;
                // 这里只清障碍层的上次回波。主图仍由 updateCosts 保持占用，直到确认。
                costmap_[i] = FREE_SPACE;
                cell.passes = cell.scan + 1 == scan_ ? cell.passes + 1 : 1;
                cell.scan = scan_;
            }
        }
    }

    std::vector<Cell> history_;
    std::optional<Transform> last_tf_;
    bool localized_ = false;
    int64_t last_stamp_ = 0;
    uint32_t scan_ = 0;
};
}  // namespace navigation

PLUGINLIB_EXPORT_CLASS(navigation::ObservedLayer, nav2_costmap_2d::Layer)
