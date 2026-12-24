#pragma once

#include "registration/registration.hpp"

#include <memory>

namespace mapping {
using registration::Pose;

struct Noise {
  double odom_rotation, odom_translation, prior_rotation, prior_translation;
};

class PoseGraph {
public:
  explicit PoseGraph(const Noise& noise);
  ~PoseGraph();
  void append(const Pose& odometry);
  void constrain(std::size_t history, const Pose& relative, double sigma);
  Pose pose(std::size_t id) const;

private:
  struct Impl;
  std::unique_ptr<Impl> graph_;
};
}  // namespace mapping
