#include "dalio.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_interfaces/msg/odometry_status.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace dalio {
using Imu = sensor_msgs::msg::Imu;
using Status = nav_interfaces::msg::OdometryStatus;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Steady = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr int64_t kMaxImuGap = 50000000;   // 50 ms
constexpr int64_t kMaxOdomGap = 200000000;
constexpr size_t kMaxScans = 3;
constexpr size_t kMaxSamples = 512;
constexpr size_t kMaxPath = 500;

int64_t stamp_ns(const builtin_interfaces::msg::Time& stamp)
{
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return 0;
    return int64_t(stamp.sec) * 1000000000LL + stamp.nanosec;
}

bool finite(const geometry_msgs::msg::Vector3& vec)
{
    return std::isfinite(vec.x) && std::isfinite(vec.y) && std::isfinite(vec.z);
}

class OdometryNode : public rclcpp::Node
{
public:
    OdometryNode() : Node("odometry")
    {
        config_ = std::make_shared<LaserMappingConfig>();
        auto& cfg = *config_;
        cfg.threads = positive_integer("mapping.threads", 3, 8);
        cfg.max_iteration = positive_integer("max_iteration", 10, 16);
        cfg.filter_size_surf = positive("filter_size_surf", 0.075);
        cfg.esti_plane_threshold = positive("esti_plane_threshold", 0.08);
        cfg.plane_threshold = positive("common.plane_threshold", 0.99);
        cfg.select_point_svd_threshold = positive("common.select_point_svd_threshold", 15.0);
        cfg.degradation_inhibition = declare_parameter<bool>("common.degradation_inhibition", false);
        cfg.acc_cov = positive("mapping.acc_cov", 0.1);
        cfg.gyr_cov = positive("mapping.gyr_cov", 0.1);
        cfg.b_acc_cov = positive("mapping.b_acc_cov", 0.0001);
        cfg.b_gyr_cov = positive("mapping.b_gyr_cov", 0.0001);
        cfg.lidar_meas_cov = positive("mapping.lidar_meas_cov", 0.0003);
        cfg.voxel_size = positive("voxel.voxel_size", 0.5);
        cfg.voxel_planarity_threshold = positive("voxel.planarity_threshold", 0.1);
        cfg.voxel_full_scan_update = declare_parameter<bool>("voxel.full_scan_update", false);
        const auto layers = declare_parameter<int64_t>("voxel.max_layer", 1);
        const auto sizes = declare_parameter<std::vector<int64_t>>("voxel.layer_point_size", {15, 8});
        if (layers < 0 || layers > 8 || sizes.size() != static_cast<size_t>(layers + 1) ||
            cfg.voxel_planarity_threshold > 1 || cfg.plane_threshold >= 1)
            throw std::invalid_argument("请核对 MultiMap 层数、每层点数和匹配阈值");
        cfg.voxel_max_layer = static_cast<int>(layers);
        for (auto n : sizes) {
            if (n < 3 || n > 100000) throw std::invalid_argument("MultiMap 每层点数无效");
            cfg.layer_point_size.push_back(static_cast<int>(n));
        }
        // 与上游 MID360 方案一致，搜索中心体素和 26 个相邻体素。
        for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
                for (int z = -1; z <= 1; ++z)
                    cfg.nearby_grids_voxel_.emplace_back(x, y, z);
        stride_ = positive_integer("point_filter_num", 1, 100);
        blind_ = positive("preprocess.blind", 0.5);
        const double offset = declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
        if (declare_parameter<int>("preprocess.timestamp_unit", 3) != 3 ||
            declare_parameter<bool>("mapping.extrinsic_est_en", false) ||
            !std::isfinite(offset) || std::abs(offset) > 1.0) {
            throw std::invalid_argument("请核对点云单位、外参与对时参数");
        }
        imu_offset_ns_ = std::llround(offset * 1e9);
        Eigen::Matrix3d base_from_imu;
        Eigen::Vector3d imu_in_base;
        load_transform("mapping.base_to_imu", imu_in_base, base_from_imu);
        load_transform("mapping.extrinsic", cfg.offset_T_L_I_, cfg.offset_R_L_I_);
        cfg.PX4_T_I_.topLeftCorner<3, 3>() = base_from_imu;
        cfg.PX4_T_I_.topRightCorner<3, 1>() = imu_in_base;
        // 地面高度投影使用 odom 的竖直方向，保留实际初始横滚和俯仰。
        cfg.gravity_align_en_ = true;
        frontend_ = std::make_unique<Frontend>(config_);

        const auto lidar = declare_parameter<std::string>("common.lid_topic", "/sensors/lidar/points");
        const auto imu = declare_parameter<std::string>("common.imu_topic", "/sensors/imu/data");
        // 单线程执行器保证传感器回调与滤波顺序一致。用数据到达触发处理，无空轮询定时器。
        lidar_sub_ = create_subscription<Cloud>(lidar, rclcpp::SensorDataQoS().keep_last(kMaxScans),
            [this](Cloud::ConstSharedPtr msg) { receive_scan(*msg); });
        imu_sub_ = create_subscription<Imu>(imu, rclcpp::SensorDataQoS().keep_last(256),
            [this](Imu::ConstSharedPtr msg) { receive_imu(std::move(msg)); });
        odom_pub_ = create_publisher<Odometry>("/odom", 5);
        if (declare_parameter<bool>("publish.body", true))
            body_pub_ = create_publisher<Cloud>("/odometry/cloud_body", 3);
        if (declare_parameter<bool>("publish.world", false))
            world_pub_ = create_publisher<Cloud>("/odometry/cloud_world", 2);
        if (declare_parameter<bool>("publish.inliers", false))
            inliers_pub_ = create_publisher<Cloud>("/debug/odometry/inliers", 2);
        if (declare_parameter<bool>("publish.path", false))
            path_pub_ = create_publisher<nav_msgs::msg::Path>("/odometry/path", 1);
        status_.reason = "等待雷达和 IMU";
        status_.header.frame_id = "odom";
        status_pub_ = create_publisher<Status>("/odometry/status", 2);
        diagnostics_pub_ = create_publisher<Diagnostics>("/diagnostics/odometry", 1);
        broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        timer_ = create_wall_timer(100ms, [this] {
            const auto now_ros = now().nanoseconds();
            const auto last = stamp_ns(status_.last_valid_stamp);
            if (last_clock_ns_ > 0 && now_ros < last_clock_ns_) {
                reset("时钟回退，等待重新初始化");
            } else if (last > 0 && now_ros - last > kMaxOdomGap && status_.state != Status::LOST) {
                set_status(Status::LOST, "里程计超过 200 ms 未更新");
            }
            last_clock_ns_ = now_ros;
            if (Steady::now() - last_status_ >= 80ms) publish_status();
            if (++ticks_ % 10 == 0 && diagnostics_pub_->get_subscription_count()) diagnostics();
        });
    }

private:
    int positive_integer(const std::string& key, int fallback, int limit)
    {
        const auto value = declare_parameter<int64_t>(key, fallback);
        if (value < 1 || value > limit) throw std::invalid_argument("整数超出范围 " + key);
        return static_cast<int>(value);
    }

    double positive(const std::string& key, double fallback)
    {
        const double number = declare_parameter<double>(key, fallback);
        if (!std::isfinite(number) || number <= 0) throw std::invalid_argument("参数必须为正数 " + key);
        return number;
    }

    void load_transform(const std::string& key, Eigen::Vector3d& origin, Eigen::Matrix3d& rotation)
    {
        const auto t = declare_parameter<std::vector<double>>(key + "_T", std::vector<double>{});
        const auto r = declare_parameter<std::vector<double>>(key + "_R", std::vector<double>{});
        if (t.size() != 3 || r.size() != 9) throw std::invalid_argument("请通过 sensors_file 配置 " + key);
        origin = Eigen::Map<const Eigen::Vector3d>(t.data());
        rotation = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(r.data());
        if (!origin.allFinite() || !rotation.allFinite() ||
            !rotation.isUnitary(1e-6) || std::abs(rotation.determinant() - 1) > 1e-6) {
            throw std::invalid_argument("无效标定 " + key);
        }
    }

    void reset(const std::string& reason)
    {
        status_.dropped_frames += scans_.size();
        samples_.clear();
        scans_.clear();
        path_.poses.clear();
        // 传感器回退可能先于定时器抵达，同一时钟跳变不能再清空已接收的新段。
        last_clock_ns_ = now().nanoseconds();
        first_imu_ns_ = last_imu_ns_ = paired_imu_ns_ = last_scan_ns_ = last_end_ns_ = 0;
        last_imu_received_ = last_scan_received_ = Steady::time_point{};
        status_.last_valid_stamp = builtin_interfaces::msg::Time{};
        status_.sample_stamp = builtin_interfaces::msg::Time{};
        status_.processing_ms = 0;
        set_status(Status::INITIALIZING, reason);
        frontend_ = std::make_unique<Frontend>(config_);
        ++resets_;
    }

    void receive_scan(const Cloud& msg)
    {
        const auto begin = Steady::now();
        Scan scan;
        if (!preprocess(msg, blind_, stride_, scan)) {
            drop("点云格式、采样时间或有效点数异常");
            return;
        }
        if (scan.start_ns < last_scan_ns_) reset("雷达时间回退，重置观测和滤波状态");
        if (scan.start_ns == last_scan_ns_ || scan.end_ns <= last_end_ns_ ||
            (!scans_.empty() && scan.end_ns <= scans_.back().end_ns)) {
            drop("重复或非递增的雷达帧");
            return;
        }
        last_scan_ns_ = scan.start_ns;
        last_scan_received_ = begin;
        if (scans_.size() >= kMaxScans) {
            const auto end_ns = scans_.front().end_ns;
            scans_.pop_front();
            discard_unpaired(end_ns, "等待 IMU 超时，丢弃积压点云");
        }
        scans_.push_back(std::move(scan));
        preprocess_ms_ = std::chrono::duration<double, std::milli>(Steady::now() - begin).count();
        process_ready();
    }

    void receive_imu(Imu::ConstSharedPtr msg)
    {
        const int64_t sample = stamp_ns(msg->header.stamp);
        if (sample <= 0 || sample <= imu_offset_ns_ || msg->header.frame_id != "imu_link" ||
            !finite(msg->angular_velocity) || !finite(msg->linear_acceleration)) {
            ++bad_imu_;
            return;
        }
        const int64_t time = sample - imu_offset_ns_;
        if (time < last_imu_ns_) reset("IMU 时间回退，重置观测和滤波状态");
        if (time == last_imu_ns_) {
            ++bad_imu_;
            return;
        }
        if (!first_imu_ns_) first_imu_ns_ = time;
        last_imu_ns_ = time;
        last_imu_received_ = Steady::now();
        if (samples_.size() >= kMaxSamples) {
            samples_.pop_front();
            ++imu_queue_evictions_;
        }
        const auto& a = msg->linear_acceleration;
        const auto& w = msg->angular_velocity;
        samples_.push_back({time, {a.x, a.y, a.z}, {w.x, w.y, w.z}});
        if (!scans_.empty() && time >= scans_.front().end_ns) process_ready();
    }

    void discard_unpaired(int64_t end_ns, const char* reason)
    {
        // 冷启动时两路订阅的首份观测可能错开。仅分型首个有效 IMU 之前的扫描。
        if (frames_ == 0 && (!first_imu_ns_ || end_ns < first_imu_ns_)) {
            ++status_.dropped_frames;
            ++pre_sync_frames_;
            set_status(Status::INITIALIZING, "等待 IMU 与点云首次同步");
            return;
        }
        drop(reason);
    }

    void reject_and_reset(const std::string& reason)
    {
        drop(reason);
        reset(reason + "，等待完整数据重新初始化");
    }

    void process_ready()
    {
        while (!scans_.empty() && last_imu_ns_ >= scans_.front().end_ns) {
            Scan scan = std::move(scans_.front());
            scans_.pop_front();
            status_.sample_stamp = rclcpp::Time(scan.end_ns, RCL_ROS_TIME);
            if (last_end_ns_ && last_end_ns_ - scan.start_ns > kMaxImuGap) {
                drop("相邻扫描重叠超过一个允许的 IMU 间隔");
                continue;
            }
            // 雷达长时间断流时，连续的 IMU 历史也可能已被队列淘汰。
            if (last_end_ns_ && scan.end_ns - last_end_ns_ > 500000000) {
                reject_and_reset("点云观测中断，帧尾间隔超过 500 ms");
                return;
            }
            std::deque<Sample> paired;
            int64_t previous = paired_imu_ns_;
            int64_t max_imu_gap = 0;
            while (!samples_.empty()) {
                const auto stamp = samples_.front().ns;
                if (stamp > scan.end_ns) break;
                if (!last_end_ns_ && stamp < scan.start_ns - kMaxOdomGap) {
                    samples_.pop_front();
                    continue;
                }
                if (previous) max_imu_gap = std::max(max_imu_gap, stamp - previous);
                previous = stamp;
                paired.push_back(std::move(samples_.front()));
                samples_.pop_front();
            }
            // 帧尾不一定落在 IMU 采样点上。跨越帧尾的空档必须按两侧实测时刻判断，
            // 不消耗下一帧样本，也不把长缺口拆成两个看似合格的短区间。
            if (previous && previous < scan.end_ns && !samples_.empty()) {
                max_imu_gap = std::max(max_imu_gap, samples_.front().ns - previous);
            }
            if (max_imu_gap > kMaxImuGap) {
                reject_and_reset("IMU 观测中断，可用采样间隔 " + std::to_string(max_imu_gap * 1e-6) + " ms 超过 50 ms");
                return;
            }
            if (paired.empty() || scan.end_ns - previous > kMaxImuGap) {
                discard_unpaired(scan.end_ns, "缺少覆盖帧尾的 IMU 观测");
                continue;
            }
            paired_imu_ns_ = previous;
            last_end_ns_ = scan.end_ns;
            Odometry odom;
            const auto begin = Steady::now();
            odom.header.stamp = status_.sample_stamp;
            Frontend::Result result;
            try {
                result = frontend_->update(std::move(scan), std::move(paired), odom);
            } catch (const std::runtime_error& error) {
                reject_and_reset(error.what());
                return;
            }
            if (result == Frontend::Result::Invalid) {
                reject_and_reset("非有限滤波状态");
                return;
            }
            if (result == Frontend::Result::NoMatch) {
                drop("有效匹配不足，跳过本帧");
                continue;
            }
            if (result == Frontend::Result::Initializing || result == Frontend::Result::FirstScan) {
                set_status(Status::INITIALIZING, result == Frontend::Result::FirstScan ?
                    "建立局部点云索引" : "等待连续静止的 IMU 样本");
                continue;
            }
            publish(odom);
            status_.processing_ms = std::chrono::duration<double, std::milli>(Steady::now() - begin).count();
            status_.last_valid_stamp = odom.header.stamp;
            set_status(Status::TRACKING, "");
            ++frames_;
        }
    }

    void publish(const Odometry& odom)
    {
        odom_pub_->publish(odom);
        const auto& pose = odom.pose.pose;
        geometry_msgs::msg::TransformStamped tf;
        tf.header = odom.header;
        tf.child_frame_id = odom.child_frame_id;
        tf.transform.translation.x = pose.position.x;
        tf.transform.translation.y = pose.position.y;
        tf.transform.translation.z = pose.position.z;
        tf.transform.rotation = pose.orientation;
        broadcaster_->sendTransform(tf);
        auto send = [&](const auto& pub, Frontend::Frame kind) {
            if (!pub || !pub->get_subscription_count()) return;
            auto cloud = frontend_->cloud(kind);
            cloud->header.stamp = odom.header.stamp;
            pub->publish(std::move(cloud));
        };
        send(body_pub_, Frontend::Frame::Body);
        send(world_pub_, Frontend::Frame::World);
        send(inliers_pub_, Frontend::Frame::Inliers);
        if (path_pub_ && path_pub_->get_subscription_count() && frames_ % 10 == 0) {
            path_.header = odom.header;
            if (path_.poses.size() >= kMaxPath) path_.poses.erase(path_.poses.begin());
            auto& point = path_.poses.emplace_back();
            point.header = odom.header;
            point.pose = pose;
            path_pub_->publish(path_);
        }
    }

    void drop(const std::string& reason)
    {
        ++status_.dropped_frames;
        set_status(status_.state == Status::LOST ? Status::LOST : Status::DEGRADED, reason);
    }

    void set_status(uint8_t state, const std::string& reason)
    {
        status_.state = state;
        status_.reason = reason;
        // 离线回放逐帧等待 sample_stamp，初始化连续多帧也必须应答。
        publish_status();
    }

    void publish_status()
    {
        last_status_ = Steady::now();
        status_.header.stamp = now();
        status_.queue_depth = scans_.size();
        status_pub_->publish(status_);
    }

    void diagnostics()
    {
        Diagnostics msg;
        msg.header.stamp = now();
        auto& info = msg.status.emplace_back();
        info.name = "odometry";
        info.hardware_id = "dalio";
        info.level = status_.state == Status::TRACKING ? info.OK :
                     status_.state == Status::LOST ? info.STALE : info.WARN;
        info.message = status_.reason.empty() ? "里程计正常" : status_.reason;
        auto add = [&](const char* key, auto value) {
            auto& item = info.values.emplace_back();
            item.key = key;
            item.value = std::to_string(value);
        };
        auto age = [](auto t) {
            return t == Steady::time_point{} ? -1.0 : std::chrono::duration<double>(Steady::now() - t).count();
        };
        const auto& stats = frontend_->metrics();
        add("frame_count", frames_);
        add("resets", resets_);
        add("invalid_imu_samples", bad_imu_);
        add("imu_queue_evictions", imu_queue_evictions_);
        add("dropped_frames", status_.dropped_frames);
        add("pre_sync_frames", pre_sync_frames_);
        add("total_ms", status_.processing_ms);
        add("preprocess_ms", preprocess_ms_);
        add("match_ms", stats.match_ms);
        add("map_insert_ms", stats.map_ms);
        add("input_points", stats.input);
        add("downsampled_points", stats.filtered);
        add("selected_points", stats.selected);
        add("matched_points", stats.matches);
        add("batches", stats.batches);
        add("weak_directions", stats.weak_directions);
        add("imu_queue_size", samples_.size());
        add("lidar_queue_size", scans_.size());
        add("imu_stamp_age_sec", last_imu_ns_ ? (now().nanoseconds() - last_imu_ns_) * 1e-9 : -1.0);
        add("lidar_stamp_age_sec", last_scan_ns_ ? (now().nanoseconds() - last_scan_ns_) * 1e-9 : -1.0);
        add("imu_receipt_age_sec", age(last_imu_received_));
        add("lidar_receipt_age_sec", age(last_scan_received_));
        diagnostics_pub_->publish(msg);
    }

    std::shared_ptr<LaserMappingConfig> config_;
    std::unique_ptr<Frontend> frontend_;
    std::deque<Sample> samples_;
    std::deque<Scan> scans_;
    int stride_ = 1;
    double blind_ = 0;
    int64_t last_clock_ns_ = 0;
    int64_t first_imu_ns_ = 0, paired_imu_ns_ = 0;
    int64_t imu_offset_ns_ = 0, last_imu_ns_ = 0, last_scan_ns_ = 0, last_end_ns_ = 0;
    uint64_t ticks_ = 0, frames_ = 0, resets_ = 0, bad_imu_ = 0;
    uint64_t pre_sync_frames_ = 0, imu_queue_evictions_ = 0;
    Steady::time_point last_status_{}, last_scan_received_{}, last_imu_received_{};
    double preprocess_ms_ = 0;
    nav_msgs::msg::Path path_;
    Status status_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
    rclcpp::Subscription<Cloud>::SharedPtr lidar_sub_;
    rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<Cloud>::SharedPtr body_pub_, world_pub_, inliers_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<Status>::SharedPtr status_pub_;
    rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace dalio

int main(int argc, char* argv[])
{
    google::InitGoogleLogging(argv[0]);
    FLAGS_logtostderr = true;
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<dalio::OdometryNode>());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("odometry"), "ODO-001 里程计无法运行，%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return 0;
}
