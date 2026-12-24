#pragma once

#include "dalio_config.hpp"

#include <deque>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace dalio {
using Cloud = sensor_msgs::msg::PointCloud2;
using Odometry = nav_msgs::msg::Odometry;

struct Scan {
    int64_t start_ns, end_ns;
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr points;
};

struct Sample {
    int64_t ns;
    Eigen::Vector3d acc, gyro;
};

bool preprocess(const Cloud& msg, double blind, unsigned stride, Scan& scan);

struct Metrics {
    size_t input = 0, filtered = 0, selected = 0, matches = 0;
    int batches = 0, weak_directions = 0;
    double match_ms = 0, map_ms = 0;
};

class LaserMappingCore;

class Frontend {
public:
    enum class Result { Initializing, FirstScan, Tracking, NoMatch, Invalid };
    enum class Frame { Body, World, Inliers };

    explicit Frontend(std::shared_ptr<LaserMappingConfig> config);
    ~Frontend();
    Result update(Scan scan, std::deque<Sample> samples, Odometry& odom);
    Cloud::UniquePtr cloud(Frame frame) const;
    const Metrics& metrics() const { return metrics_; }

private:
    bool stationary(std::deque<Sample>& samples);
    bool pose(const Eigen::Vector3d& gyro, Odometry& odom) const;

    std::shared_ptr<LaserMappingConfig> config_;
    std::unique_ptr<LaserMappingCore> core_;
    std::deque<Sample> window_;
    int64_t epoch_ns_ = 0;
    Metrics metrics_;
};
}  // namespace dalio
