#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>

namespace cloud_filter {
using Vec = Eigen::Vector3f;

struct GroundConfig {
    float min_radius, max_radius, cell_size, cell_span;
    float max_slope, tolerance, smoothing, hold;
    int64_t min_cells;
};

// 拟合 base_link 下的局部平面 z = ax + by + c。按水平格子均衡采样，
// 排除格内高度跨度过大的墙面，避免窄视野或墙面下沿被误当作地面。
class Ground {
public:
    explicit Ground(GroundConfig config) : config_(config) {
        const auto& c = config_;
        if (c.min_radius >= c.max_radius || c.cell_size < 0.02f ||
            c.max_radius / c.cell_size > 200 || c.min_cells < 3 || c.max_slope > 1.0f ||
            c.tolerance > c.cell_span || c.hold > 1.0f) {
            throw std::invalid_argument("近距地面栅格、坡度或保持时间参数无效");
        }
        side_ = static_cast<int>(std::ceil(2 * c.max_radius / c.cell_size)) + 1;
        cells_.resize(side_ * side_);
    }

    void begin_frame() {
        for (int i : occupied_) cells_[i] = Cell{};
        occupied_.clear();
        candidates_.clear();
        need_coverage_ = false;
    }

    void add(const Vec& p, uint32_t offset_ns = 0) {
        const int index = cell_index(p);
        if (index < 0) return;
        auto& cell = cells_[index];
        if (cell.count++ == 0) {
            occupied_.push_back(index);
            cell.lowest = p;
            cell.high = p.z();
        } else {
            if (p.z() < cell.lowest.z()) cell.lowest = p;
            cell.high = std::max(cell.high, p.z());
        }
        cell.sum += p;
        cell.offset_sum += offset_ns;
    }

    void reset() {
        last_good_ = 0;
        need_coverage_ = false;
    }

    bool available(int64_t stamp) const {
        return last_good_ && stamp >= last_good_ && (stamp - last_good_) * 1e-9 <= config_.hold;
    }

    bool needs_coverage() const { return need_coverage_; }

    struct Observation {
        Vec point;
        uint32_t offset_ns;
    };

    // 只记录本帧实际观测到的纯地面格。补充的历史点不能代代传递。
    void collect(std::vector<Observation>& output) const {
        output.clear();
        for (int index : occupied_) {
            const auto& cell = cells_[index];
            if (!ground_candidate(cell)) continue;
            const Vec center = cell.sum / static_cast<float>(cell.count);
            if (consistent(center)) {
                output.push_back({center, static_cast<uint32_t>(cell.offset_sum / cell.count)});
            }
        }
    }

    // 已配对的实测点只补足当前视野空缺。禁止覆盖当前的障碍物、替代拟合或重复计数。
    void support(const Vec& p) {
        if (!need_coverage_ || !consistent(p)) return;
        const int index = cell_index(p);
        if (index < 0 || cells_[index].count || cells_[index].support) return;
        auto& cell = cells_[index];
        occupied_.push_back(index);
        cell.support = true;
        cell.lowest = p;
    }

    bool recheck(int64_t stamp) {
        if (!need_coverage_ || !available(stamp) || check_footprint() <= kMinSpread) return false;
        need_coverage_ = false;
        return accept(stamp);
    }

    // 每帧独立拟合，前帧平面仅用于一致性校验与平滑。
    bool update(int64_t stamp) {
        reason_.clear();
        for (int index : occupied_) {
            const auto& cell = cells_[index];
            if (ground_candidate(cell)) {
                candidates_.push_back(cell.sum / static_cast<float>(cell.count));
            }
        }
        return fit() && accept(stamp);
    }

    float origin_z() const { return plane_.z(); }
    float relative_height(const Vec& p) const { return residual(p, plane_); }
    const std::string& reason() const { return reason_; }

private:
    static constexpr double kMinSpread = 0.02;

    int cell_index(const Vec& p) const {
        const float r2 = p.head<2>().squaredNorm();
        const auto& c = config_;
        if (r2 < c.min_radius * c.min_radius || r2 > c.max_radius * c.max_radius ||
            p.z() < -1.7f || p.z() > 0.35f) return -1;
        const int x = static_cast<int>((p.x() + c.max_radius) / c.cell_size);
        const int y = static_cast<int>((p.y() + c.max_radius) / c.cell_size);
        return x * side_ + y;
    }

    bool consistent(const Vec& p) const {
        return std::abs(residual(p, estimate_)) <= config_.tolerance &&
               std::abs(residual(p, model_)) <= config_.tolerance;
    }

    bool accept(int64_t stamp) {
        need_coverage_ = false;
        reason_.clear();
        if (available(stamp)) {
            const Vec delta = estimate_ - plane_;
            if (std::abs(delta.z()) > 0.15f || delta.head<2>().norm() > 0.3f) {
                reason_ = "地面高度或倾角跳变";
                return false;
            }
            const float dt = static_cast<float>((stamp - last_good_) * 1e-9);
            plane_ += (1.0f - std::exp(-dt / config_.smoothing)) * delta;
        } else {
            plane_ = estimate_;
        }
        last_good_ = stamp;
        return true;
    }

    struct Cell {
        Vec sum = Vec::Zero();
        Vec lowest = Vec::Zero();
        float high = 0;
        int count = 0;
        uint64_t offset_sum = 0;
        bool support = false;
    };

    bool ground_candidate(const Cell& cell) const {
        // 只用机身原点以下的完整格估计脚下地面。先统计全格高度，
        // 避免把机身以上的墙面裁切成“地面”。障碍输出仍检查全部原始回波。
        return cell.count && cell.high < 0 && cell.high - cell.lowest.z() <= config_.cell_span;
    }

    static float residual(const Vec& p, const Vec& plane) {
        return p.z() - (plane.x() * p.x() + plane.y() * p.y() + plane.z());
    }

    bool plausible(const Vec& plane) const {
        return plane.allFinite() && plane.head<2>().squaredNorm() <= config_.max_slope * config_.max_slope &&
               plane.z() <= -0.02f && plane.z() >= -1.5f;
    }

    static Eigen::Matrix2d scatter_matrix(const Eigen::Matrix3d& normal) {
        const auto count = normal(2, 2);
        const Eigen::Vector2d mean = normal.topRightCorner<2, 1>() / count;
        return normal.topLeftCorner<2, 2>() / count - mean * mean.transpose();
    }

    static double spread(const Eigen::Matrix2d& scatter) {
        return scatter.trace() > 0 ? scatter.determinant() / scatter.trace() : 0;
    }

    double check_footprint(bool current_only = false) {
        // 近墙时回波集中在一条窄带。稠密带会掩盖两侧实际可见的地面。
        // 只取同时符合本帧 RANSAC 与最小二乘平面的实测点，避免跨帧机身俯仰干扰。
        footprint_.clear();
        Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
        for (int index : occupied_) {
            const auto& cell = cells_[index];
            // 墙脚的最低点只用于空间复核，格内高点仍参与障碍筛选。
            const Vec v = cell.support || cell.high - cell.lowest.z() > config_.cell_span
                ? cell.lowest : cell.sum / static_cast<float>(cell.count);
            if (!consistent(v)) continue;
            const Eigen::Vector3d row(v.x(), v.y(), 1);
            normal.noalias() += row * row.transpose();
            footprint_.push_back(row);
        }
        const auto size = static_cast<int64_t>(footprint_.size());
        if (size < config_.min_cells) return 0;
        const auto scatter = scatter_matrix(normal);
        const auto coverage = spread(scatter);
        if (coverage > kMinSpread || size < config_.min_cells + 2) return coverage;

        // 沿短主轴各去掉一个最外侧离群点，再从两端成对加入实测格。
        // 只取最外侧 min_cells 个格可能在另一轴退化，因此继续纳入内侧观测。
        const auto theta = 0.5 * std::atan2(2 * scatter(0, 1), scatter(0, 0) - scatter(1, 1));
        const Eigen::Vector3d axis(-std::sin(theta), std::cos(theta), 0);
        std::sort(footprint_.begin(), footprint_.end(),
                  [&](const auto& a, const auto& b) { return a.dot(axis) < b.dot(axis); });
        if (current_only) {
            // 即使用最有利的点权重，方差也不会超过跨度平方的四分之一。
            // 本帧两端各剔除两个孤立点后没有足够跨度，禁止用历史面替代本帧观测。
            const double width = (footprint_[size - 3] - footprint_[2]).dot(axis);
            need_coverage_ = width * width > 4 * kMinSpread;
        }
        normal.setZero();
        double best = coverage;
        for (int64_t i = 0; i < size - 2; ++i) {
            const auto& row = footprint_[i % 2 ? size - 2 - i / 2 : 1 + i / 2];
            normal.noalias() += row * row.transpose();
            if (i + 1 >= config_.min_cells && i % 2) {
                best = std::max(best, spread(scatter_matrix(normal)));
                if (best > kMinSpread) break;
            }
        }
        return best;
    }

    bool fit() {
        const int size = static_cast<int>(candidates_.size());
        if (size < config_.min_cells) {
            reason_ = "地面候选格不足，当前 " + std::to_string(size);
            return false;
        }

        // 固定种子使同一录包可复现。比候选面明显更低的格子会降低评分，避免选中台阶顶面。
        std::minstd_rand sequence(47);
        auto sample = [&]() -> const Vec& { return candidates_[sequence() % size]; };
        Vec best = Vec::Zero();
        const auto min_score = std::max<int64_t>(config_.min_cells, (size + 3) / 4);
        int max_score = 0;
        float best_support = 0;
        // 根据当前一致率估算 RANSAC 采样预算。最低 1/4 内点时取三点的
        // 理想成功率为 1/64，按漏检概率 0.001 估算约 440 次，稠密地面只需 48 次。
        int budget = 440;
        for (int trial = 0; trial < budget; ++trial) {
            const Vec& a = sample();
            const Vec& b = sample();
            const Vec& c = sample();
            const Vec normal = (b - a).cross(c - a);
            if (std::abs(normal.z()) < 0.03f) continue;
            const Vec model = Vec(-normal.x(), -normal.y(), normal.dot(a)) / normal.z();
            if (!plausible(model)) continue;
            int score = 0;
            float support = 0;
            for (const auto& v : candidates_) {
                const float error = residual(v, model);
                if (std::abs(error) <= config_.tolerance) {
                    ++score;
                    const float d = error / config_.tolerance;
                    support += 1.f - d * d;
                } else if (error < -2 * config_.tolerance) {
                    --score;
                    --support;
                }
            }
            max_score = std::max(max_score, score);
            // 先过格数和比例硬门限，再按截断残差择优，避免稍多的墙脚点拉歪整面。
            if (score >= min_score && support > best_support) {
                best_support = support;
                best = model;
                const double p = static_cast<double>(score) / size;
                budget = score == size ? 48 : std::clamp(
                    static_cast<int>(std::ceil(std::log(.001) / std::log1p(-p * p * p))), 48, 440);
            }
        }
        if (best_support <= 0) {
            reason_ = "地面一致性不足，评分 " + std::to_string(max_score) + "/" + std::to_string(size)
                    + "，最低要求 " + std::to_string(min_score);
            return false;
        }

        // 用一致格子重新拟合。二维支撑若退化为窄直线，则无法确定地面倾角。
        Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
        Eigen::Matrix3d coverage_normal = Eigen::Matrix3d::Zero();
        Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
        for (const auto& v : candidates_) {
            const double d = residual(v, best) / config_.tolerance;
            if (std::abs(d) > 1.) continue;
            const double weight = 1. - d * d;
            const Eigen::Vector3d row(v.x(), v.y(), 1);
            coverage_normal.noalias() += row * row.transpose();
            normal.noalias() += weight * row * row.transpose();
            rhs.noalias() += weight * row * v.z();
        }
        const auto solver = normal.ldlt();
        if (solver.info() != Eigen::Success || solver.rcond() < 1e-8) {
            reason_ = "地面估计退化";
            return false;
        }
        const Vec refined = solver.solve(rhs).cast<float>();
        if (!plausible(refined)) {
            reason_ = "地面坡度或高度异常";
            return false;
        }
        model_ = best;
        estimate_ = refined;
        double coverage = spread(scatter_matrix(coverage_normal));
        if (coverage <= kMinSpread) coverage = check_footprint(true);
        if (coverage <= kMinSpread) {
            reason_ = "地面二维覆盖不足，散布值 " + std::to_string(coverage);
            return false;
        }
        return true;
    }

    GroundConfig config_;
    std::string reason_;
    int side_ = 0;
    std::vector<Cell> cells_;
    std::vector<int> occupied_;
    std::vector<Vec> candidates_;
    std::vector<Eigen::Vector3d> footprint_;
    Vec model_ = Vec::Zero(), estimate_ = Vec::Zero();
    bool need_coverage_ = false;
    Vec plane_ = Vec::Zero();
    int64_t last_good_ = 0;
};
}  // namespace cloud_filter
