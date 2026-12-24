#include "dalio.hpp"

#include <cstring>
#include <sensors/lidar_points.hpp>

namespace dalio {
bool preprocess(const Cloud& msg, double blind, unsigned stride, Scan& scan)
{
    if (!sensors::valid_lidar_layout(msg) || !stride) return false;
    scan.start_ns = int64_t(msg.header.stamp.sec) * 1000000000LL + msg.header.stamp.nanosec;
    if (scan.start_ns <= 0) return false;

    scan.points = std::make_shared<pcl::PointCloud<pcl::PointXYZINormal>>();
    scan.points->reserve((msg.width + stride - 1) / stride);
    uint32_t offset = 0, accepted = 0;
    for (size_t i = 0; i < msg.width; ++i) {
        sensors::LidarPoint raw;
        std::memcpy(&raw, msg.data.data() + i * sizeof(raw), sizeof(raw));
        // 先取全帧时间，再做质量过滤，抽点或滤掉末点不能改变积分终点。
        if (raw.offset_time < offset || raw.offset_time > 200000000U) return false;
        offset = raw.offset_time;
        if (!sensors::valid_lidar_point(raw) ||
            raw.x * raw.x + raw.y * raw.y + raw.z * raw.z <= blind * blind || accepted++ % stride) continue;
        pcl::PointXYZINormal point;
        point.x = raw.x;
        point.y = raw.y;
        point.z = raw.z;
        point.intensity = raw.reflectivity;
        point.curvature = offset * 1e-6f;  // DALIO 逐点相对时间为毫秒
        scan.points->push_back(point);
    }
    scan.end_ns = scan.start_ns + offset;
    return scan.points->size() >= 10;
}
}  // namespace dalio
