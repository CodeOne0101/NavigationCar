#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace registration {

using Points = std::vector<Eigen::Vector3f>;
using Pose = Eigen::Isometry3d;

struct Settings {
  double leaf_m = 0.20;
  double correspondence_m = 2.0;
  double overlap_m = 0.60;
  double min_overlap = 0.35;
  double max_mse = 0.50;
  int min_points = 300;
  int max_iterations = 40;
  int threads = 2;
  void validate() const;
};

struct RegistrationResult {
  Pose transform = Pose::Identity();  // T_target_source
  bool converged = false;
  std::string reason;
  double mse = std::numeric_limits<double>::infinity();
  double overlap = 0.0;
  double elapsed_ms = 0.0;
  std::size_t source_points = 0, target_points = 0, matched = 0, iterations = 0;
  std::size_t attempts = 0, selected = 0;
  bool valid() const { return converged && reason.empty(); }
};

// 单帧支持度只查询已建好的目标索引，不再求解第二次位姿。
struct Support {
  std::size_t points = 0, matched = 0;
  double overlap = 0., mse = std::numeric_limits<double>::infinity();
  std::string reason;
};

// 一份目标对应一份降采样、协方差和 KD 树，连续扫描复用同一索引。
class Target {
public:
  explicit Target(const Points& points, const Settings& settings);
  std::size_t size() const;
  Support support(const Points& points, const Pose& pose) const;

private:
  struct Index;
  std::shared_ptr<const Index> index_;
  Settings settings_;
  friend RegistrationResult align(const Points&, const Target&, const Pose&, const std::vector<Pose>&);
};

// 备选初值共享同一份源点协方差和目标索引。默认只从给定初值求解一次。
RegistrationResult align(const Points& source, const Target& target, const Pose& initial_pose,
                         const std::vector<Pose>& alternatives = {});
Points downsample(const Points& points, double leaf_m);

}  // namespace registration
