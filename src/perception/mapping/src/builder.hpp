#pragma once

#include "pose_graph.hpp"
#include <loop_closure/detector.hpp>
#include <map>
#include <vector>

namespace mapping {
using registration::Points;

struct Settings {
  double distance, angle, interval, leaf;
  int limit, neighbors, candidates;
  double loop_interval, max_correction, max_rotation, sigma, fitness_scale;
  double map_leaf, z_min, z_max;
  Noise noise;
  registration::Settings registration;
  void validate() const;
};

struct Frame {
  int64_t stamp;
  Pose odom;
  Pose optimized;
  Points cloud;
};

class Builder {
public:
  Builder(const Settings& settings, loop_closure::Detector* detector);
  bool needed(int64_t stamp, const Pose& pose) const;
  void add(int64_t stamp, const Pose& pose, const Points& cloud);
  Points map() const;
  Pose correction() const;
  const std::vector<Frame>& frames() const { return frames_; }

  struct Stats {
    std::size_t candidates = 0, attempts = 0, accepted = 0;
    std::map<std::string, int> rejected;
    double registration_ms = 0.;
  } stats;

private:
  Points submap(std::size_t id, int neighbors) const;
  bool close_loop(std::size_t current, const Points& source,
                  const loop_closure::LoopCandidate& candidate);

  Settings cfg_;
  PoseGraph graph_;
  loop_closure::Detector* detector_;
  std::vector<Frame> frames_;
  int64_t last_search_ = 0;
};
}  // namespace mapping
