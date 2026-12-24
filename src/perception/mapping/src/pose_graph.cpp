#include "pose_graph.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace mapping {
namespace {
gtsam::SharedNoiseModel diagonal(double angle, double translation) {
  return gtsam::noiseModel::Diagonal::Sigmas(
      (gtsam::Vector6() << angle, angle, angle, translation, translation, translation).finished());
}

gtsam::ISAM2Params parameters() {
  gtsam::ISAM2Params options;
  options.relinearizeThreshold = .01;
  options.relinearizeSkip = 1;
  return options;
}
}  // namespace

struct PoseGraph::Impl {
  explicit Impl(const Noise& noise)
      : isam(parameters()), odom(diagonal(noise.odom_rotation, noise.odom_translation)),
        prior(diagonal(noise.prior_rotation, noise.prior_translation)) {}
  gtsam::ISAM2 isam;
  gtsam::SharedNoiseModel odom, prior;
  gtsam::Pose3 last;
  std::size_t count = 0;
};

PoseGraph::PoseGraph(const Noise& noise) : graph_(std::make_unique<Impl>(noise)) {}
PoseGraph::~PoseGraph() = default;

void PoseGraph::append(const Pose& odometry) {
  auto& g = *graph_;
  const std::size_t id = g.count;
  const gtsam::Pose3 raw(odometry.matrix());
  gtsam::NonlinearFactorGraph factors;
  gtsam::Values initial;
  if (id == 0) {
    factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(0, raw, g.prior);
    initial.insert(id, raw);
  } else {
    const auto delta = g.last.between(raw);
    factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(id - 1, id, delta, g.odom);
    initial.insert(id, g.isam.calculateEstimate<gtsam::Pose3>(id - 1).compose(delta));
  }
  g.isam.update(factors, initial);
  g.last = raw;
  ++g.count;
}

void PoseGraph::constrain(std::size_t history, const Pose& relative, double sigma) {
  auto& g = *graph_;
  if (!g.count || history >= g.count - 1 || !relative.matrix().allFinite() ||
      !std::isfinite(sigma) || sigma <= 0.) throw std::invalid_argument("无效回环约束");
  const auto robust = gtsam::noiseModel::Robust::Create(
    gtsam::noiseModel::mEstimator::Cauchy::Create(1.), gtsam::noiseModel::Isotropic::Sigma(6, sigma));
  gtsam::NonlinearFactorGraph factors;
  factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      history, g.count - 1, gtsam::Pose3(relative.matrix()), robust);
  g.isam.update(factors, gtsam::Values());
  for (int i = 0; i < 4; ++i) g.isam.update();
}

Pose PoseGraph::pose(std::size_t id) const {
  return Pose(graph_->isam.calculateEstimate<gtsam::Pose3>(id).matrix());
}
}  // namespace mapping
