#pragma once

#include "registration/registration.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <algorithm>
#include <array>
#include <cstring>
#include <map>
#include <optional>
#include <stdexcept>

namespace registration {
using Odometry = nav_msgs::msg::Odometry;
using CloudMsg = sensor_msgs::msg::PointCloud2;

inline CloudMsg map_message(const Points& points, const builtin_interfaces::msg::Time& stamp) {
  static_assert(sizeof(Eigen::Vector3f) == 12);
  if (points.empty() || points.size() > UINT32_MAX / 12)
    throw std::invalid_argument("MAP-002 地图为空或超出单帧消息限制");
  CloudMsg msg;
  msg.header.frame_id = "map"; msg.header.stamp = stamp;
  msg.height = 1; msg.width = points.size(); msg.is_dense = true;
  msg.point_step = 12; msg.row_step = msg.point_step * msg.width;
  for (int i = 0; i < 3; ++i) {
    auto& f = msg.fields.emplace_back();
    f.name = std::string(1, "xyz"[i]); f.count = 1; f.offset = i * 4;
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
  }
  msg.data.resize(msg.row_step);
  std::memcpy(msg.data.data(), points.data(), msg.row_step);
  return msg;
}

inline int64_t stamp_ns(const builtin_interfaces::msg::Time& value) {
  return value.sec < 0 || value.nanosec >= 1000000000U ? -1 :
    static_cast<int64_t>(value.sec) * 1000000000LL + value.nanosec;
}

inline Pose to_pose(const Odometry& odom) {
  const auto& q = odom.pose.pose.orientation;
  const auto& t = odom.pose.pose.position;
  Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
  Pose pose = Pose::Identity();
  pose.translation() << t.x, t.y, t.z;
  if (!pose.translation().allFinite() || !rotation.coeffs().allFinite() ||
      std::abs(rotation.norm() - 1.) > 1.e-2)
    throw std::invalid_argument("里程计位置或四元数无效");
  pose.linear() = rotation.normalized().toRotationMatrix();
  return pose;
}

inline geometry_msgs::msg::TransformStamped map_tf(const Pose& pose,
                                                    const builtin_interfaces::msg::Time& stamp) {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = stamp;
  tf.header.frame_id = "map";
  tf.child_frame_id = "odom";
  auto& t = tf.transform.translation;
  t.x = pose.translation().x(); t.y = pose.translation().y(); t.z = pose.translation().z();
  auto& r = tf.transform.rotation;
  const Eigen::Quaterniond q(pose.linear());
  r.x = q.x(); r.y = q.y(); r.z = q.z(); r.w = q.w();
  return tf;
}

// 新前端 16 字节，历史包 48 字节。只按明确声明的 x/y/z 字段读取。
inline Points xyz(const CloudMsg& cloud) {
  using Field = sensor_msgs::msg::PointField;
  std::array<std::size_t, 3> offsets{};
  if (cloud.is_bigendian || !cloud.height || !cloud.width || cloud.point_step < 12 ||
      static_cast<uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
      static_cast<uint64_t>(cloud.row_step) * cloud.height > cloud.data.size())
    throw std::invalid_argument("机体点云布局或长度无效");
  std::array<bool, 3> found{};
  for (const auto& field : cloud.fields) {
    if (field.name.size() != 1 || field.name[0] < 'x' || field.name[0] > 'z') continue;
    const auto i = field.name[0] - 'x';
    if (found[i] || field.count != 1 || field.datatype != Field::FLOAT32 ||
        field.offset > cloud.point_step - 4)
      throw std::invalid_argument("机体点云 x/y/z 必须为唯一的 FLOAT32 字段");
    found[i] = true;
    offsets[i] = field.offset;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    if (!found[i]) throw std::invalid_argument("机体点云缺少 x/y/z 字段");
    for (std::size_t j = 0; j < i; ++j)
      if (offsets[i] < offsets[j] + 4 && offsets[j] < offsets[i] + 4)
        throw std::invalid_argument("机体点云 x/y/z 字段重叠");
  }
  Points points;
  points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  for (std::size_t row = 0; row < cloud.height; ++row) {
    const auto* data = cloud.data.data() + row * cloud.row_step;
    for (std::size_t col = 0; col < cloud.width; ++col, data += cloud.point_step) {
      Eigen::Vector3f point;
      for (std::size_t k = 0; k < 3; ++k) std::memcpy(&point[k], data + offsets[k], sizeof(float));
      if (point.allFinite() && point.squaredNorm() < 1.e8f) points.push_back(point);
    }
  }
  return points;
}

struct Observation {
  int64_t stamp;
  Odometry::ConstSharedPtr odom;
  CloudMsg::ConstSharedPtr cloud;
};

// 接收回调在同一个互斥组串行执行。匹配后立即释放比本帧更旧的孤立消息。
class PairBuffer {
public:
  explicit PairBuffer(std::size_t limit = 12) : limit_(limit) {
    if (limit < 1 || limit > 1024) throw std::invalid_argument("配对缓存容量越界");
  }
  std::optional<Observation> add(Odometry::ConstSharedPtr msg) {
    const auto t = stamp_ns(msg->header.stamp);
    if (msg->header.frame_id != "odom" || msg->child_frame_id != "base_link" ||
        t <= last_ || !odom_.emplace(t, std::move(msg)).second) {
      ++dropped;
      return {};
    }
    return match(t);
  }
  std::optional<Observation> add(CloudMsg::ConstSharedPtr msg) {
    const auto t = stamp_ns(msg->header.stamp);
    if (msg->header.frame_id != "base_link" || t <= last_ ||
        !clouds_.emplace(t, std::move(msg)).second) {
      ++dropped;
      return {};
    }
    return match(t);
  }
  void reset(int64_t last = 0) { dropped += pending(); last_ = last; odom_.clear(); clouds_.clear(); }
  std::size_t pending() const { return odom_.size() + clouds_.size(); }
  std::size_t dropped = 0, paired = 0, peak = 0;

private:
  std::size_t limit_;
  int64_t last_ = 0;
  std::map<int64_t, Odometry::ConstSharedPtr> odom_;
  std::map<int64_t, CloudMsg::ConstSharedPtr> clouds_;
  std::optional<Observation> match(int64_t t) {
    auto o = odom_.find(t);
    auto c = clouds_.find(t);
    std::optional<Observation> result;
    if (o != odom_.end() && c != clouds_.end()) {
      result = Observation{t, std::move(o->second), std::move(c->second)};
      odom_.erase(o);
      clouds_.erase(c);
      ++paired;
      last_ = t;
    }
    auto trim = [&](auto& queue) {
      while (!queue.empty() && (queue.begin()->first <= last_ || queue.size() > limit_)) {
        queue.erase(queue.begin());
        ++dropped;
      }
    };
    trim(odom_);
    trim(clouds_);
    peak = std::max(peak, pending());
    return result;
  }
};
}  // namespace registration
