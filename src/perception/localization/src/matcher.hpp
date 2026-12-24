#pragma once
#include "registration/observation.hpp"
#include <optional>
#include <vector>

namespace localization {
using registration::Observation;
using registration::Points;
using registration::Pose;

struct Limits {
  double xy, z, yaw, tilt;
  const char* rejects(const Pose& a, const Pose& b) const;
};

struct Options {
  double radius, reindex, alpha, xy_step, z_step, rotation_step, initial_z;
  Limits correction, consistency;
  registration::Settings registration;
  double initial_search = 0.;
  void validate() const;
  Pose smooth(const Pose& prediction, const Pose& match) const;
};

struct Match {
  Pose candidate = Pose::Identity();
  Pose base = Pose::Identity();
  registration::RegistrationResult result;
  registration::Support latest;
  std::size_t index_builds = 0;
  double ms = 0., dx = 0., dy = 0., dz = 0., yaw = 0., tilt = 0.;
};

Points load_map(const std::string& path);

class Matcher {
public:
  Matcher(Options options, Points map);
  bool valid_anchor(const registration::CloudMsg& cloud) const;
  Match match(const std::vector<Observation>& scans, const Pose& map_to_odom, bool confirmed);

private:
  Options cfg_;
  Points map_;
  Eigen::Vector3d center_;
  std::unique_ptr<registration::Target> index_;
  std::size_t index_builds_ = 0;
};
}  // namespace localization
