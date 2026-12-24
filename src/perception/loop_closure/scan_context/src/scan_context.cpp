// 源自 SC-LIO-SAM 的 Scancontext.cpp。原 BSD-3-Clause 许可随包安装。
// Copyright (c) 2020, Tixiao Shan
#include "loop_closure/detector.hpp"
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace scan_context {
using namespace loop_closure;

class ScanContext final : public Detector {
  static constexpr int rings = 20, sectors = 60;
  static constexpr double tau = 6.283185307179586;
  using Matrix = Eigen::Matrix<float, rings, sectors>;
  struct Descriptor {
    std::uint64_t id;
    Eigen::Matrix<float, rings, 1> key;
    Matrix normalized;
  };
  Settings cfg_;
  std::deque<Descriptor> history_;

  Descriptor describe(const Keyframe& frame) const {
    // 每个极坐标网格取最高值。以负无穷区分空格和低于传感器的地面。
    Matrix heights = Matrix::Constant(-std::numeric_limits<float>::infinity());
    for (const auto& p : frame.submap) {
      if (!p.allFinite()) continue;
      const double r = std::hypot(p.x(), p.y());
      if (r > cfg_.radius_m || r < .01) continue;
      const double bearing = std::atan2(p.y(), p.x());
      const int ring = std::min(rings - 1, static_cast<int>(r * rings / cfg_.radius_m));
      const int sector = static_cast<int>((bearing < 0. ? bearing + tau : bearing) * sectors / tau) % sectors;
      auto& height = heights(ring, sector);
      height = std::max(height, static_cast<float>(p.z() + cfg_.sensor_height_m));
    }
    heights = heights.array().isFinite().select(heights, 0.f);
    Descriptor result{frame.id, heights.rowwise().mean(), heights};
    for (int i = 0; i < sectors; ++i) result.normalized.col(i).normalize();
    return result;
  }

  static std::pair<double, int> distance(const Matrix& current, const Matrix& historical) {
    // 60 个候选角全部比较。归一化列预先缓存，避免每个候选反复归一化或搬移矩阵。
    double best = 1.;
    int shift = 0;
    for (int yaw = 0; yaw < sectors; ++yaw) {
      double similarity = 0.;
      int valid = 0;
      for (int i = 0; i < sectors; ++i) {
        const auto a = current.col(i), b = historical.col((i + yaw) % sectors);
        if (a.squaredNorm() < .5f || b.squaredNorm() < .5f) continue;
        similarity += a.dot(b);
        ++valid;
      }
      if (valid >= 6 && 1. - similarity / valid < best) {
        best = std::max(0., 1. - similarity / valid);
        shift = yaw;
      }
    }
    return {best, shift};
  }

public:
  void reset() override { history_.clear(); }

  void configure(const Settings& settings) override {
    if (settings.exclude_recent < 1 || settings.candidates < 1 ||
        settings.history_limit <= settings.exclude_recent || settings.history_limit > 100000 ||
        !std::isfinite(settings.radius_m) || settings.radius_m <= 0. ||
        !std::isfinite(settings.max_distance) || settings.max_distance <= 0. ||
        settings.max_distance >= 1. || !std::isfinite(settings.sensor_height_m))
      throw std::invalid_argument("Scan Context 检索距离、半径或历史长度无效");
    cfg_ = settings;
    reset();
  }

  std::vector<LoopCandidate> detect(const Keyframe& frame) override {
    if (!history_.empty() && frame.id <= history_.back().id)
      throw std::invalid_argument("关键帧编号必须严格递增，切换会话时请清空检测器");
    auto current = describe(frame);
    std::vector<std::pair<float, std::size_t>> keys;
    for (std::size_t i = 0; i + cfg_.exclude_recent < history_.size(); ++i)
      keys.emplace_back((current.key - history_[i].key).squaredNorm(), i);
    const auto count = std::min(keys.size(), static_cast<std::size_t>(cfg_.candidates));
    std::partial_sort(keys.begin(), keys.begin() + count, keys.end());
    std::vector<LoopCandidate> result;
    for (std::size_t i = 0; i < count; ++i) {
      const auto& previous = history_[keys[i].second];
      const auto [score, shift] = distance(current.normalized, previous.normalized);
      if (score > cfg_.max_distance) continue;
      Eigen::Isometry3d guess = Eigen::Isometry3d::Identity();
      guess.linear() = Eigen::AngleAxisd(tau * shift / sectors, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      result.push_back({previous.id, score, guess});
    }
    std::sort(result.begin(), result.end(), [](const auto& l, const auto& r) {
      return std::tie(l.score, l.history_id) < std::tie(r.score, r.history_id);
    });
    history_.push_back(std::move(current));
    if (history_.size() > static_cast<std::size_t>(cfg_.history_limit)) history_.pop_front();
    return result;
  }
};
}  // namespace scan_context

PLUGINLIB_EXPORT_CLASS(scan_context::ScanContext, loop_closure::Detector)
