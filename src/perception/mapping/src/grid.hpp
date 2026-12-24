#pragma once
#include "builder.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <array>
#include <filesystem>
#include <fstream>

namespace mapping {
using Grid = nav_msgs::msg::OccupancyGrid;

struct Projection {
  double resolution, radius, base_height, min_height, max_height, half_length, half_width;
  Eigen::Vector3d lidar;

  // 每次从关键帧的优化位姿生成，回环后不保留旧墙。只清除真实射线覆盖过的格子。
  Grid render(const std::vector<Frame>& frames) const {
    if (frames.empty()) throw std::runtime_error("缺少建图关键帧");
    Grid out;
    out.header.frame_id = "map";
    auto& info = out.info;
    info.resolution = resolution;
    info.origin.orientation.w = 1.;
    Eigen::Vector2d lo = frames.front().optimized.translation().head<2>(), hi = lo;
    for (const auto& f : frames) {
      lo = lo.cwiseMin(f.optimized.translation().head<2>());
      hi = hi.cwiseMax(f.optimized.translation().head<2>());
    }
    const double pad = radius + lidar.norm() + 1.;
    lo = ((lo.array() - pad) / resolution).floor() * resolution;
    hi.array() += pad;
    if (!lo.allFinite() || !hi.allFinite() || (hi-lo).maxCoeff() / resolution > 5000)
      throw std::runtime_error("栅格超出室内场地范围，请检查里程计");
    info.origin.position.x = lo.x();
    info.origin.position.y = lo.y();
    const int w = info.width = std::ceil((hi.x()-lo.x()) / resolution);
    const int h = info.height = std::ceil((hi.y()-lo.y()) / resolution);
    out.data.assign(w*h, -1);
    std::vector<int> touched(w*h, -1);
    std::vector<uint8_t> hits(w*h, 0);
    auto cell = [&](const Eigen::Vector2d& p) -> Eigen::Vector2i {
      return ((p-lo) / resolution).array().floor().cast<int>();
    };
    for (int frame = 0; frame < static_cast<int>(frames.size()); ++frame) {
      const auto& f = frames[frame];
      const auto origin = cell((f.optimized * lidar).head<2>());
      // 高度沿重力对齐的 odom 竖直方向计算，避免车体俯仰把远处地面抬成墙。
      const Eigen::Vector3d up = f.odom.linear().row(2).transpose();
      // 同一方位优先采用最近的障碍。没有障碍时，地面回波给出最远可清除位置。
      struct Ray { double distance = 0.; Eigen::Vector2i end; bool hit = false; };
      std::array<Ray, 1440> rays{};
      for (const auto& p : f.cloud) {
        const double height = base_height + up.dot(p.cast<double>());
        if (height < -0.08 || height > max_height ||
            (std::abs(p.x()) < half_length && std::abs(p.y()) < half_width)) continue;
        const Eigen::Vector2d v = p.head<2>().cast<double>() - lidar.head<2>();
        const double d = v.norm();
        if (d < 0.01 || d > radius) continue;
        const bool hit = height >= min_height;
        auto& ray = rays[static_cast<size_t>((std::atan2(v.y(),v.x()) + M_PI) * 720 / M_PI) % rays.size()];
        if (ray.hit ? (!hit || d >= ray.distance) : (!hit && d <= ray.distance)) continue;
        ray = {d, cell((f.optimized * p.cast<double>()).head<2>()), hit};
      }
      for (const auto& r : rays) {
        if (!r.distance) continue;
        const auto delta = r.end - origin;
        const int n = std::max(1,delta.cwiseAbs().maxCoeff());
        for (int i = 0; i <= n; ++i) {
          const int x = origin.x() + std::lround(double(delta.x())*i/n);
          const int y = origin.y() + std::lround(double(delta.y())*i/n);
          if (x < 0 || x >= w || y < 0 || y >= h) break;
          const int index = y*w+x;
          // 同一帧占用优先。临时障碍需后续两个关键帧的有效穿越射线才清除。
          if (r.hit && i == n) hits[index] = 2;
          else if (touched[index] != frame && hits[index]) --hits[index];
          touched[index] = frame;
          out.data[index] = hits[index] ? 100 : 0;
        }
      }
    }
    return out;
  }
};

inline void save_grid(const std::filesystem::path& path, const Grid& map) {
  const auto& info = map.info;
  std::ofstream image, params;
  image.exceptions(std::ios::failbit | std::ios::badbit);
  params.exceptions(std::ios::failbit | std::ios::badbit);
  image.open(path/"map.pgm", std::ios::binary);
  image << "P5\n" << info.width << " " << info.height << "\n255\n";
  for (int y = info.height-1; y >= 0; --y)
    for (unsigned x = 0; x < info.width; ++x) {
      const auto v = map.data[y*info.width+x];
      image.put(v == 100 ? 0 : v == 0 ? 254 : 205);
    }
  image.close();
  params.open(path/"map.yaml");
  params << "image: map.pgm\nmode: trinary\nresolution: " << info.resolution
         << "\norigin: [" << info.origin.position.x << ", " << info.origin.position.y
         << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
  params.close();
}
}  // namespace mapping
