#include "registration/registration.hpp"

#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/util/downsampling.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace registration {
namespace {
using Cloud = small_gicp::PointCloud;
using Clock = std::chrono::steady_clock;
bool valid_points(const Points& points) {
  return std::all_of(points.begin(), points.end(), [](const auto& point) {
    return point.allFinite() && point.cwiseAbs().maxCoeff() < 1.e4f;
  });
}

Support measure(const Cloud& source, const small_gicp::KdTree<Cloud>& tree,
                const Pose& pose, const Settings& cfg) {
  Support result;
  result.points = source.size();
  if (result.points < static_cast<std::size_t>(cfg.min_points)) {
    result.reason = "source_too_sparse";
    return result;
  }
  // 全部点计入均方距离，不能丢弃远点来抬高评分。
  double sum_sq = 0.;
  for (const auto& p : source.points) {
    std::size_t id;
    double sq;
    if (!tree.nearest_neighbor_search(pose.matrix() * p, &id, &sq) || !std::isfinite(sq)) {
      result.reason = "invalid_neighbor";
      return result;
    }
    sum_sq += sq;
    if (sq <= cfg.overlap_m * cfg.overlap_m) ++result.matched;
  }
  result.mse = sum_sq / result.points;
  result.overlap = static_cast<double>(result.matched) / result.points;
  if (result.overlap < cfg.min_overlap) result.reason = "low_overlap";
  else if (result.mse > cfg.max_mse) result.reason = "excessive_mse";
  return result;
}
}  // namespace

struct Target::Index {
  Cloud::Ptr cloud;
  std::shared_ptr<small_gicp::KdTree<Cloud>> tree;
};

void Settings::validate() const {
  if (!std::isfinite(leaf_m) || leaf_m < .01 || leaf_m > 2. ||
      !std::isfinite(correspondence_m) || correspondence_m <= 0. ||
      !std::isfinite(overlap_m) || overlap_m <= 0. || overlap_m > correspondence_m ||
      !std::isfinite(min_overlap) || min_overlap <= 0. || min_overlap > 1. ||
      !std::isfinite(max_mse) || max_mse <= 0. || min_points < 10 ||
      max_iterations < 1 || max_iterations > 500 || threads < 1 || threads > 32) {
    throw std::invalid_argument("配准参数无效，请检查分辨率、点数、距离、重叠率及线程数");
  }
}

Target::Target(const Points& points, const Settings& settings) : settings_(settings) {
  settings_.validate();
  if (points.size() < static_cast<std::size_t>(settings.min_points) || !valid_points(points)) return;
  auto index = std::make_shared<Index>();
  std::tie(index->cloud, index->tree) =
    small_gicp::preprocess_points(points, settings.leaf_m, 10, settings.threads);
  index_ = std::move(index);
}

std::size_t Target::size() const { return index_ ? index_->cloud->size() : 0; }

Support Target::support(const Points& points, const Pose& pose) const {
  Support result;
  if (size() < static_cast<std::size_t>(settings_.min_points)) result.reason = "target_too_sparse";
  else if (!pose.matrix().allFinite()) result.reason = "invalid_transform";
  else if (!valid_points(points)) result.reason = "invalid_source";
  else return measure(*small_gicp::voxelgrid_sampling(Cloud(points), settings_.leaf_m),
                      *index_->tree, pose, settings_);
  return result;
}

Points downsample(const Points& points, double leaf_m) {
  if (!std::isfinite(leaf_m) || leaf_m < .01 || !valid_points(points))
    throw std::invalid_argument("体素大小无效或点云有非有限值");
  const auto sampled = small_gicp::voxelgrid_sampling(Cloud(points), leaf_m);
  Points result;
  result.reserve(sampled->size());
  for (const auto& point : sampled->points) result.push_back(point.head<3>().cast<float>());
  return result;
}

RegistrationResult align(const Points& points, const Target& target, const Pose& initial_pose,
                         const std::vector<Pose>& alternatives) {
  const auto start = Clock::now();
  RegistrationResult result;
  auto finish = [&](const char* reason = nullptr) {
    if (reason) result.reason = reason;
    result.elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    return result;
  };
  const auto& cfg = target.settings_;
  const auto min_points = static_cast<std::size_t>(cfg.min_points);
  result.target_points = target.size();
  if (result.target_points < min_points) return finish("target_too_sparse");
  auto valid_pose = [](const Pose& pose) {
    return pose.matrix().allFinite() && pose.linear().isUnitary(1e-5) && pose.linear().determinant() > 0.;
  };
  if (!valid_pose(initial_pose) || !std::all_of(alternatives.begin(), alternatives.end(), valid_pose))
    return finish("invalid_initial_pose");
  if (points.size() < min_points) return finish("source_too_sparse");
  if (!valid_points(points)) return finish("invalid_source");
  const auto source = small_gicp::preprocess_points(points, cfg.leaf_m, 10, cfg.threads).first;
  result.source_points = source->size();
  if (source->size() < min_points) return finish("source_too_sparse");

  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = cfg.correspondence_m;
  setting.max_iterations = cfg.max_iterations;
  setting.num_threads = cfg.threads;
  const auto& index = *target.index_;
  for (std::size_t i = 0; i <= alternatives.size(); ++i) {
    const Pose& seed = i == 0 ? initial_pose : alternatives[i - 1];
    const auto fit = small_gicp::align(*index.cloud, *source, *index.tree, seed, setting);
    RegistrationResult trial;
    trial.transform = fit.T_target_source;
    trial.iterations = fit.iterations;
    trial.converged = fit.converged;
    trial.source_points = source->size();
    trial.target_points = target.size();
    trial.selected = i;
    if (!valid_pose(trial.transform)) trial.reason = "invalid_transform";
    else if (fit.num_inliers < 10) trial.reason = "insufficient_correspondences";
    else {
      const auto quality = measure(*source, *index.tree, trial.transform, cfg);
      trial.matched = quality.matched;
      trial.mse = quality.mse;
      trial.overlap = quality.overlap;
      trial.reason = fit.converged ? quality.reason : "not_converged";
    }
    // 候选必须独立通过全部质量检查。都失败时保留名义初值的拒绝原因。
    if (i == 0 || (trial.valid() && (!result.valid() || trial.mse < result.mse)))
      result = std::move(trial);
  }
  result.attempts = alternatives.size() + 1;
  return finish();
}

}  // namespace registration
