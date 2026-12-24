#include "builder.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace mapping {
namespace {
double angle(const Pose& pose) { return Eigen::AngleAxisd(pose.linear()).angle(); }

void append(Points& cloud, const Points& body, const Pose& pose) {
  const auto transform = pose.cast<float>();
  for (const auto& p : body) cloud.push_back(transform * p);
}
}  // namespace

void Settings::validate() const {
  registration.validate();
  for (double v : {distance, angle, interval, leaf, loop_interval, max_correction, max_rotation,
                   sigma, fitness_scale, map_leaf, noise.odom_rotation, noise.odom_translation,
                   noise.prior_rotation, noise.prior_translation})
    if (!std::isfinite(v) || v <= 0.) throw std::invalid_argument("建图参数必须为有限正数");
  if (!std::isfinite(z_min) || !std::isfinite(z_max) || z_min >= z_max || map_leaf < .01 ||
      leaf < .01 || limit < 2 || limit > 100000 || neighbors < 0 || neighbors > 50 ||
      candidates < 1 || candidates > 30)
    throw std::invalid_argument("请检查建图高度、关键帧数量和子图窗口");
}

Builder::Builder(const Settings& cfg, loop_closure::Detector* detector)
    : cfg_(cfg), graph_(cfg.noise), detector_(detector) { cfg.validate(); }

bool Builder::needed(int64_t stamp, const Pose& pose) const {
  if (frames_.empty()) return true;
  const auto& last = frames_.back();
  if ((stamp - last.stamp) * 1.e-9 < cfg_.interval) return false;
  const Pose delta = last.odom.inverse() * pose;
  return delta.translation().norm() >= cfg_.distance || angle(delta) >= cfg_.angle;
}

void Builder::add(int64_t stamp, const Pose& pose, const Points& cloud) {
  const auto id = frames_.size();
  if (id >= static_cast<std::size_t>(cfg_.limit))
    throw std::runtime_error("达到关键帧上限，请分段采集或显式调整 keyframe.limit");
  auto filtered = registration::downsample(cloud, cfg_.leaf);
  if (filtered.empty()) throw std::runtime_error("关键帧没有有效点");
  graph_.append(pose);
  frames_.push_back({stamp, pose, graph_.pose(id), std::move(filtered)});
  if (!detector_) return;
  auto local = submap(id, cfg_.neighbors);
  const auto candidates = detector_->detect({id, stamp, frames_.back().optimized, local});
  stats.candidates += candidates.size();
  if (candidates.empty() || (stamp - last_search_) * 1.e-9 < cfg_.loop_interval) return;
  last_search_ = stamp;
  for (int i = 0; i < std::min(static_cast<int>(candidates.size()), cfg_.candidates); ++i) {
    // 同一帧至多添加一条最佳几何约束，避免相邻子图重复加权。
    if (close_loop(id, local, candidates[i])) {
      for (std::size_t j = 0; j <= id; ++j) frames_[j].optimized = graph_.pose(j);
      break;
    }
  }
}

Points Builder::submap(std::size_t id, int neighbors) const {
  Points result;
  const auto half = static_cast<std::size_t>(neighbors);
  const auto start = id > half ? id - half : 0;
  const auto end = std::min(frames_.size(), id + half + 1);
  const auto center = frames_.at(id).optimized.inverse();
  result.reserve((end - start) * frames_[id].cloud.size());
  for (auto i = start; i < end; ++i)
    append(result, frames_[i].cloud, center * frames_[i].optimized);
  return registration::downsample(result, cfg_.registration.leaf_m);
}

bool Builder::close_loop(std::size_t id, const Points& source,
                         const loop_closure::LoopCandidate& candidate) {
  const auto history = candidate.history_id;
  if (history >= id || id - history <= static_cast<std::size_t>(2 * cfg_.neighbors)) {
    ++stats.rejected["overlapping_windows"];
    return false;
  }
  const auto previous = submap(history, cfg_.neighbors);
  const registration::Target target(previous, cfg_.registration);
  const Pose relative = frames_[history].optimized.inverse() * frames_[id].optimized;
  std::vector<Pose> guesses{relative};
  if (candidate.initial_pose) guesses.push_back(*candidate.initial_pose);
  for (const auto& initial : guesses) {
    ++stats.attempts;
    const auto result = registration::align(source, target, initial);
    stats.registration_ms += result.elapsed_ms;
    if (!result.valid()) {
      ++stats.rejected[result.reason];
      continue;
    }
    const Pose delta = relative.inverse() * result.transform;
    if (delta.translation().norm() > cfg_.max_correction || angle(delta) > cfg_.max_rotation) {
      ++stats.rejected["correction_out_of_bounds"];
      continue;
    }
    graph_.constrain(history, result.transform,
                     cfg_.sigma * (1. + cfg_.fitness_scale * std::sqrt(result.mse)));
    ++stats.accepted;
    return true;
  }
  return false;
}

Pose Builder::correction() const {
  const auto& last = frames_.back();
  return last.optimized * last.odom.inverse();
}

Points Builder::map() const {
  // 增量累积每格质心，避免一次性拼接所有历史点及其协方差。
  struct Cell { double x = 0., y = 0., z = 0.; uint64_t n = 0; };
  std::unordered_map<uint64_t, Cell> grid;
  for (const auto& frame : frames_) {
    const auto tf = frame.optimized.cast<float>();
    for (const auto& point : frame.cloud) {
      const Eigen::Vector3f p = tf * point;
      if (p.z() < cfg_.z_min || p.z() > cfg_.z_max) continue;
      uint64_t key = 0;
      for (int d = 0; d < 3; ++d) {
        const double k = std::floor(p[d] / cfg_.map_leaf) + 1048576.;
        if (!std::isfinite(k) || k < 0. || k >= 2097152.)
          throw std::runtime_error("地图范围超出体素索引，请检查里程计");
        key = (key << 21) | static_cast<uint64_t>(k);
      }
      auto& cell = grid[key];
      cell.x += p.x(); cell.y += p.y(); cell.z += p.z(); ++cell.n;
    }
  }
  Points result;
  result.reserve(grid.size());
  for (const auto& [key, cell] : grid)
    result.emplace_back(cell.x / cell.n, cell.y / cell.n, cell.z / cell.n);
  return result;
}
}  // namespace mapping
