#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <sensor_msgs/msg/point_cloud2.hpp>

// MID360 统一小端布局。点通过 memcpy 写入字节数组，避免未对齐的指针解引用。
namespace sensors {
struct LidarPoint {
    float x, y, z, reflectivity;
    uint8_t tag, line;
    uint16_t padding;
    uint32_t offset_time;  // 相对帧头的纳秒数，瞬时仿真为零
};
static_assert(sizeof(LidarPoint) == 24 && offsetof(LidarPoint, offset_time) == 20);

inline void init_cloud(sensor_msgs::msg::PointCloud2& cloud, std::size_t capacity) {
    using Field = sensor_msgs::msg::PointField;
    cloud.header.frame_id = "mid360_frame";
    cloud.height = 1;
    cloud.width = 0;
    cloud.is_dense = false;
    cloud.is_bigendian = false;
    cloud.point_step = sizeof(LidarPoint);
    cloud.row_step = 0;
    cloud.fields.clear();
    cloud.fields.reserve(7);
    auto field = [&](const char* name, uint32_t offset, uint8_t type) {
        auto& f = cloud.fields.emplace_back();
        f.name = name;
        f.offset = offset;
        f.datatype = type;
        f.count = 1;
    };
    field("x", 0, Field::FLOAT32);
    field("y", 4, Field::FLOAT32);
    field("z", 8, Field::FLOAT32);
    field("reflectivity", 12, Field::FLOAT32);
    field("tag", 16, Field::UINT8);
    field("line", 17, Field::UINT8);
    field("offset_time", 20, Field::UINT32);
    cloud.data.resize(capacity * sizeof(LidarPoint));
}

// 里程计和障碍点云共用结构及逐点质量检查，防止错误字段被当成时间或距离。
inline bool valid_lidar_layout(const sensor_msgs::msg::PointCloud2& msg)
{
    if (msg.header.frame_id != "mid360_frame" || msg.header.stamp.sec < 0 ||
        msg.header.stamp.nanosec >= 1000000000U || msg.width == 0 || msg.width > 1000000 ||
        msg.height != 1 || msg.is_bigendian || msg.point_step != sizeof(LidarPoint) ||
        msg.row_step != msg.width * sizeof(LidarPoint) || msg.data.size() != msg.row_step) {
        return false;
    }
    static const auto fields = [] {
        sensor_msgs::msg::PointCloud2 reference;
        init_cloud(reference, 0);
        return reference.fields;
    }();
    return msg.fields == fields;
}
inline bool valid_lidar_point(const LidarPoint& point) {
    return point.line <= 3 && (point.tag & 0x30) < 0x20 && std::isfinite(point.x) &&
           std::isfinite(point.y) && std::isfinite(point.z) && std::isfinite(point.reflectivity);
}

inline void append_point(sensor_msgs::msg::PointCloud2& cloud, const LidarPoint& point) {
    std::memcpy(cloud.data.data() + cloud.row_step, &point, sizeof(point));
    ++cloud.width;
    cloud.row_step += sizeof(point);
}
}  // namespace sensors
