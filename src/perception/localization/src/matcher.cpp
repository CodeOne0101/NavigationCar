#include "matcher.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>

namespace localization {
namespace {
double yaw(const Eigen::Matrix3d& rotation) {
  return std::atan2(rotation(1, 0), rotation(0, 0));
}

double tilt(const Eigen::Matrix3d& rotation) {
  return std::acos(std::clamp(rotation(2, 2), -1., 1.));
}
}  // namespace

const char* Limits::rejects(const Pose& a, const Pose& b) const {
  const auto delta = b.translation() - a.translation();
  const Eigen::Matrix3d rotation = b.linear() * a.linear().transpose();
  if (delta.head<2>().norm() > xy) return "xy_correction";
  if (std::abs(delta.z()) > z) return "z_correction";
  if (std::abs(localization::yaw(rotation)) > yaw) return "yaw_correction";
  if (localization::tilt(rotation) > tilt) return "tilt_correction";
  return nullptr;
}

void Options::validate() const {
  registration.validate();
  if (!std::isfinite(initial_search) || initial_search < 0. || initial_search > .25)
    throw std::invalid_argument("定位初值搜索距离须在 0–0.25 m 内");
  for (double v : {radius, reindex, alpha, xy_step, z_step, rotation_step, initial_z,
                   correction.xy, correction.z, correction.yaw, correction.tilt,
                   consistency.xy, consistency.z, consistency.yaw, consistency.tilt})
    if (!std::isfinite(v) || v <= 0.) throw std::invalid_argument("定位参数须为有限正数");
  if (alpha > 1. || reindex >= radius || correction.xy > 2. || correction.z > .60 ||
      correction.yaw > .70 || correction.tilt > .30 || initial_z > 2. ||
      xy_step > .12 || z_step > .05 || rotation_step > .05 ||
      consistency.xy > .25 || consistency.z > .15 || consistency.yaw > .12 || consistency.tilt > .10 ||
      registration.max_mse > .50 || registration.min_overlap < .35 || registration.min_points < 300)
    throw std::invalid_argument("定位参数超过已校验的修正或匹配边界");
}

Pose Options::smooth(const Pose& prediction, const Pose& match) const {
  Pose pose = prediction;
  Eigen::Vector3d delta = alpha * (match.translation() - pose.translation());
  const double xy = delta.head<2>().norm();
  if (xy > xy_step) delta.head<2>() *= xy_step / xy;
  delta.z() = std::clamp(delta.z(), -z_step, z_step);
  pose.translation() += delta;
  const Eigen::Quaterniond a(prediction.linear()), b(match.linear());
  const double angle = a.angularDistance(b);
  pose.linear() = a.slerp(angle > 0. ? std::min(alpha, rotation_step / angle) : alpha, b)
                      .normalized().toRotationMatrix();
  return pose;
}

Matcher::Matcher(Options options, Points map) : cfg_(options), map_(std::move(map)) {
  cfg_.validate();
  if (map_.size() < static_cast<std::size_t>(cfg_.registration.min_points))
    throw std::runtime_error("MAP-002 先验点数不足，请检查地图文件");
}

bool Matcher::valid_anchor(const registration::CloudMsg& cloud) const {
  auto points = registration::xyz(cloud);
  const double radius_sq = cfg_.radius * cfg_.radius;
  points.erase(std::remove_if(points.begin(), points.end(), [radius_sq](const auto& p) {
    return p.squaredNorm() > radius_sq;
  }), points.end());
  const auto minimum = static_cast<std::size_t>(cfg_.registration.min_points);
  return points.size() >= minimum &&
         registration::downsample(points, cfg_.registration.leaf_m).size() >= minimum;
}

Match Matcher::match(const std::vector<Observation>& scans, const Pose& map_to_odom, bool confirmed) {
  const auto start = std::chrono::steady_clock::now();
  Match out;
  out.base = registration::to_pose(*scans.back().odom);
  const Pose expected = map_to_odom * out.base;
  const auto center = expected.translation();
  const double radius_sq = cfg_.radius * cfg_.radius;
  if (!index_ || (center - center_).norm() >= cfg_.reindex) {
    Points target;
    for (const auto& p : map_) {
      if ((p.cast<double>() - center).squaredNorm() <= radius_sq) target.push_back(p);
    }
    index_ = std::make_unique<registration::Target>(target, cfg_.registration);
    center_ = center;
    ++index_builds_;
  }
  out.index_builds = index_builds_;
  // 各帧先转到最新机体系。只在局部索引和当前裁剪球的共同范围内取点。
  Points source, latest;
  const auto base_inv = out.base.inverse();
  // 按实际收到的字节约束预分配，损坏的 width 不得触发巨量分配。
  source.reserve(scans.size() * std::min<std::size_t>(scans.back().cloud->width,
                                                    scans.back().cloud->data.size() / 12));
  for (const auto& scan : scans) {
    const auto transform = (base_inv * registration::to_pose(*scan.odom)).cast<float>();
    auto& selected = scan.stamp == scans.back().stamp ? latest : source;
    for (const auto& p : registration::xyz(*scan.cloud)) {
      const Eigen::Vector3f local = transform * p;
      if (local.squaredNorm() <= radius_sq &&
          (expected * local.cast<double>() - center_).squaredNorm() <= radius_sq)
        selected.push_back(local);
    }
  }
  if (latest.size() < static_cast<std::size_t>(cfg_.registration.min_points)) {
    out.result.reason = "latest_source_too_sparse";
  } else {
    source.insert(source.end(), latest.begin(), latest.end());
    // 双面薄墙可能使同一初值稳定贴到另一面。只在尚未确认时比较有限的水平候选。
    std::vector<Pose> alternatives;
    if (!confirmed && cfg_.initial_search > 0.) {
      const Eigen::Rotation2Dd heading(yaw(expected.linear()));
      alternatives.reserve(4);
      for (const auto& axis : {Eigen::Vector2d::UnitX(), Eigen::Vector2d::UnitY()}) {
        for (double offset : {cfg_.initial_search, -cfg_.initial_search}) {
          auto& seed = alternatives.emplace_back(expected);
          seed.translation().head<2>() += heading * (offset * axis);
        }
      }
    }
    out.result = registration::align(source, *index_, expected, alternatives);
  }
  if (out.result.converged && out.result.transform.matrix().allFinite()) {
    const Pose& measured = out.result.transform;
    const Eigen::Vector3d delta = measured.translation() - expected.translation();
    const Eigen::Matrix3d rotation = measured.linear() * expected.linear().transpose();
    out.dx = delta.x(); out.dy = delta.y(); out.dz = delta.z();
    out.yaw = yaw(rotation); out.tilt = tilt(rotation);
    auto limits = cfg_.correction;
    if (!confirmed) limits.z = cfg_.initial_z;
    if (auto reason = limits.rejects(expected, measured); reason && out.result.valid()) out.result.reason = reason;
    // 子图提供配准初值和结构，只有最新帧自身也支持该结果才允许更新有效时刻。
    if (out.result.valid()) {
      out.latest = index_->support(latest, measured);
      if (!out.latest.reason.empty()) out.result.reason = "latest_" + out.latest.reason;
    }
    out.candidate = (confirmed ? cfg_.smooth(expected, measured) : measured) * base_inv;
  }
  out.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  return out;
}
}  // namespace localization
