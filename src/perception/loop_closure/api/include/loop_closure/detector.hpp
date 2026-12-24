#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <vector>

namespace loop_closure {

struct Keyframe {
  std::uint64_t id;
  std::int64_t stamp_ns;
  Eigen::Isometry3d pose;
  // 关键帧机体系下的几何点，仅在本次 detect 调用期间有效。
  const std::vector<Eigen::Vector3f>& submap;
};

struct LoopCandidate {
  std::uint64_t history_id;
  double score;  // 距离，越小越相似
  std::optional<Eigen::Isometry3d> initial_pose;  // T_history_current
};

struct Settings {
  int exclude_recent = 20;
  int candidates = 3;
  double max_distance = 0.35;
  double radius_m = 40.;
  double sensor_height_m = 0.;
  int history_limit = 10000;
};

class Detector {
public:
  virtual ~Detector() = default;
  virtual void configure(const Settings& settings) = 0;
  virtual std::vector<LoopCandidate> detect(const Keyframe& frame) = 0;
  virtual void reset() = 0;
};

}  // namespace loop_closure
