#include "near_field.hpp"

#include <chrono>
#include <array>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <unordered_set>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_interfaces/msg/obstacle_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensors/lidar_points.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace cloud_filter {
using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Status = nav_interfaces::msg::ObstacleStatus;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Transforms = tf2_msgs::msg::TFMessage;
using Odometry = nav_msgs::msg::Odometry;
using Steady = std::chrono::steady_clock;
constexpr float kUnknown = std::numeric_limits<float>::quiet_NaN();
constexpr int64_t kFutureTolerance = 30000000;  // 30 ms，允许相邻 DDS 通道的短时到达差

class CloudFilter final : public rclcpp::Node {
public:
    CloudFilter() : Node("cloud_filter"),
        min_height_(positive("min_height", 0.06)), max_height_(positive("max_height", 1.2)),
        half_length_(positive("half_length", 0.22)), half_width_(positive("half_width", 0.19)),
        voxel_(positive("voxel_size", 0.06)), max_age_ns_(positive("max_age_s", 0.3) * 1e9),
        base_height_(positive("base_height", 0.12)), ground_(base_height_), near_field_(voxel_),
        require_near_(declare_parameter<bool>("require_near_field", false)) {
        if (min_height_ >= max_height_ || voxel_ < 0.005f || voxel_ > 0.5f || max_age_ns_ > 1000000000) {
            throw std::invalid_argument("高度阈值、体素尺寸或点云时效无效");
        }
        status_.header.frame_id = "base_link";
        status_.ground_z = kUnknown;
        status_.clearance = kUnknown;
        status_.reason = "等待有效雷达观测";
        status_pub_ = create_publisher<Status>("/perception/obstacle_status", 2);
        diagnostics_ = create_publisher<Diagnostics>("/diagnostics/cloud_filter", 2);
        output_ = create_publisher<Cloud>("/perception/obstacles", rclcpp::SensorDataQoS().keep_last(2));
        clearing_ = create_publisher<Cloud>("/perception/clearing", rclcpp::SensorDataQoS().keep_last(2));
        near_output_ = create_publisher<Cloud>("/perception/near_obstacles", rclcpp::SensorDataQoS().keep_last(2));
        debug_ = create_publisher<Cloud>("/debug/cloud", rclcpp::SensorDataQoS().keep_last(1));
        // 仅接受正式标定发布的固定外参，不依赖历史里程计或动态 TF 的最新值。
        fixed_ = create_subscription<Transforms>("/tf_static", rclcpp::QoS(20).transient_local(),
            [this](Transforms::ConstSharedPtr msg) { extrinsics(*msg); });
        timer_ = create_wall_timer(100ms, [this] { heartbeat(); });
        pair_timeout_ = create_wall_timer(kPairWait, [this] {
            pair_timeout_->cancel();
            if (pending_) reject("等待扫描末点的同帧里程计超时", false, true);
        });
        pair_timeout_->cancel();
    }

private:
    struct Point {
        Vec body;
        Vec sensor;
        uint32_t offset_ns;
    };

    float positive(const char* key, double fallback) {
        const double value = declare_parameter<double>(key, fallback);
        if (!std::isfinite(value) || value < 1e-6 || value > 1000) {
            throw std::invalid_argument(std::string("参数超出有效范围 ") + key);
        }
        return static_cast<float>(value);
    }

    void extrinsics(const Transforms& msg) {
        for (const auto& tf : msg.transforms) {
            if (tf.child_frame_id != "mid360_frame") continue;
            const auto& t = tf.transform.translation;
            const auto& r = tf.transform.rotation;
            const Vec translation(t.x, t.y, t.z);
            const Eigen::Quaternionf q(r.w, r.x, r.y, r.z);
            if (tf.header.frame_id != "base_link" || !translation.allFinite() || translation.norm() > 5 ||
                !q.coeffs().allFinite() || std::abs(q.squaredNorm() - 1) > 1e-4f) {
                conflict_ = true;
            } else {
                const auto rotation = q.normalized().toRotationMatrix();
                if (has_transform_ && (!rotation.isApprox(rotation_, 1e-5f) ||
                    (translation - translation_).norm() > 1e-5f)) conflict_ = true;
                rotation_ = rotation;
                translation_ = translation;
                has_transform_ = true;
            }
            if (conflict_) {
                reset_window();
                reject("雷达静态外参异常或冲突，请核对唯一标定来源");
            }
        }
    }

    void reset_window() {
        window_.clear();
        near_field_.clear();
        clear_pending();
    }

    void clear_pending() {
        if (pending_) {
            pair_timeout_->cancel();
            pending_.reset();
        }
    }

    int64_t clock_ns() {
        const auto current = now().nanoseconds();
        // 时钟重置后重新建立位姿窗口。普通坏帧不能清掉已见采样的上界。
        if (last_seen_ns_ - current > kFutureTolerance) {
            last_seen_ns_ = 0;
            reset_window();
        }
        return current;
    }

    bool has_consumer() const {
        return output_->get_subscription_count() || clearing_->get_subscription_count() ||
               status_pub_->get_subscription_count() ||
               near_output_->get_subscription_count();
    }

    void heartbeat() {
        const bool filtering = has_consumer();
        const bool needed = filtering || debug_->get_subscription_count();
        if (filtering && !odometry_) {
            odometry_ = create_subscription<Odometry>("/odom", 4,
                [this](Odometry::ConstSharedPtr msg) { on_odom(*msg); });
        } else if (!filtering && odometry_) {
            odometry_.reset();
            reset_window();
            last_seen_ns_ = 0;
            reject("等待有效雷达观测", true);
        }
        if (!needed) {
            input_.reset();
            return;
        }
        if (!input_) {
            input_ = create_subscription<Cloud>("/sensors/lidar/points", rclcpp::SensorDataQoS().keep_last(1),
                [this](Cloud::ConstSharedPtr msg) { on_cloud(std::move(msg)); });
        }
        if (!filtering) return;
        const auto now_ns = clock_ns();
        if (sample_ns_ && (now_ns - sample_ns_ > max_age_ns_ || sample_ns_ - now_ns > kFutureTolerance)) {
            reset_window();
            reject("雷达观测超时或时钟回退", true);
        } else if (!pending_ && Steady::now() - last_report_ >= 80ms) {
            report();
        }
        if (diagnostics_->get_subscription_count() && Steady::now() - last_diagnostic_ >= 1s) {
            diagnose();
        }
    }

    void diagnose() {
        last_diagnostic_ = Steady::now();
        Diagnostics msg;
        const auto current = now();
        msg.header.stamp = current;
        auto& state = msg.status.emplace_back();
        state.name = "cloud_filter";
        state.level = status_.valid ? state.OK : state.WARN;
        state.message = status_.valid ? "障碍点云有效" : status_.reason;
        auto add = [&](const char* key, auto value) {
            auto& field = state.values.emplace_back();
            field.key = key;
            field.value = std::to_string(value);
        };
        add("sample_ns", sample_ns_);
        add("age_sec", sample_ns_ ? (current.nanoseconds() - sample_ns_) * 1e-9 : -1.0);
        add("limit_sec", max_age_ns_ * 1e-9);
        add("input_points", status_.input_points);
        add("output_points", status_.output_points);
        add("ground_z", status_.ground_z);
        add("processing_ms", status_.processing_ms);
        add("ground_samples", ground_.samples());
        add("pair_wait_ms", pair_wait_ms_);
        add("near_measured", near_measured_);
        add("near_projected", near_projected_);
        add("low_obstacle_voxels", near_field_.cached());
        diagnostics_->publish(msg);
    }

    void report() {
        if (!status_pub_->get_subscription_count()) return;
        last_report_ = Steady::now();
        status_.header.stamp = now();
        status_pub_->publish(status_);
    }

    void reject(const std::string& reason, bool clear_sample = false, bool recoverable = false) {
        clear_pending();
        // 单帧未配对时冻结输出，保留已观测的盲区障碍。时基重置后不可跨坐标系重投影。
        if (clear_sample) window_.clear();
        if (!recoverable) near_field_.clear();
        near_measured_ = near_projected_ = 0;
        if (clear_sample) {
            status_.sample_stamp = builtin_interfaces::msg::Time{};
            status_.input_points = 0;
            sample_ns_ = 0;
        }
        status_.valid = false;
        status_.recoverable = recoverable;
        status_.near_stamp = builtin_interfaces::msg::Time{};
        status_.clearance = kUnknown;
        status_.reason = reason;
        status_.output_points = 0;
        status_.ground_z = kUnknown;
        status_.processing_ms = clear_sample ? 0 : elapsed_ms();
        report();
    }

    float elapsed_ms() const {
        return std::chrono::duration<float, std::milli>(Steady::now() - received_).count();
    }

    void on_odom(const Odometry& msg) {
        // 负秒会使 rclcpp::Time 抛异常，非法纳秒也不能归一化成另一帧的采样时刻。
        const auto& time = msg.header.stamp;
        const int64_t stamp = time.sec < 0 || time.nanosec >= 1000000000U
            ? 0 : rclcpp::Time(time).nanoseconds();
        const auto age = clock_ns() - stamp;
        const auto& p = msg.pose.pose.position;
        const auto& r = msg.pose.pose.orientation;
        const Eigen::Quaterniond q(r.w, r.x, r.y, r.z);
        const Eigen::Vector3d t(p.x, p.y, p.z);
        if (msg.header.frame_id != "odom" || msg.child_frame_id != "base_link" ||
            stamp <= 0 || age < -kFutureTolerance || age > max_age_ns_ || !t.allFinite() ||
            !q.coeffs().allFinite() || std::abs(q.squaredNorm() - 1.) > 1e-4 ||
            q.toRotationMatrix()(2, 2) < 0.85) {
            window_.clear();
            near_field_.clear();
            if (pending_ || near_required()) reject("近场配对里程计无效");
            return;
        }
        if (!window_.pose(stamp, Eigen::Translation3d(t) * q.normalized())) {
            near_field_.clear();
            if (pending_ || near_required()) return reject("里程计回退、断流或姿态跳变");
        }
        if (!pending_ || stamp < end_ns_) return;
        if (stamp != end_ns_ || Steady::now() - received_ >= kPairWait || age + end_ns_ - sample_ns_ > max_age_ns_) {
            return reject("扫描末点的同帧里程计缺失或迟到", false, true);
        }
        pair_timeout_->cancel();
        pair_wait_ms_ = elapsed_ms();
        auto cloud = std::move(pending_);
        publish_obstacles(*cloud);
    }

    bool near_required() const { return require_near_ || near_output_->get_subscription_count(); }

    void on_cloud(Cloud::ConstSharedPtr cloud) {
        if (pending_) reject("下一帧到达前未收到配对里程计", false, true);
        const auto& msg = *cloud;
        received_ = Steady::now();
        pair_wait_ms_ = 0.f;
        if (debug_->get_subscription_count() && received_ - last_debug_ >= 400ms) {
            last_debug_ = received_;
            debug_->publish(msg);
        }
        if (!has_consumer()) return;
        if (!sensors::valid_lidar_layout(msg)) return reject("雷达点云布局、帧名或点数异常", true);
        const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
        const auto age = clock_ns() - stamp;
        if (stamp <= 0 || age > max_age_ns_ || age < -kFutureTolerance || stamp <= last_seen_ns_) {
            return reject("雷达时间无效、重复、回退或超时", true);
        }
        last_seen_ns_ = stamp;
        status_.sample_stamp = msg.header.stamp;
        status_.input_points = msg.width;
        sample_ns_ = stamp;
        if (!has_transform_ || conflict_) return reject("雷达静态外参缺失或冲突");

        points_.clear();
        points_.reserve(msg.width);
        uint32_t offset = 0;
        for (std::size_t i = 0; i < msg.width; ++i) {
            sensors::LidarPoint raw;
            std::memcpy(&raw, msg.data.data() + i * sizeof(raw), sizeof(raw));
            if (raw.offset_time < offset || raw.offset_time > 200000000U) {
                return reject("逐点时间倒退或偏移超出扫描周期", true);
            }
            offset = raw.offset_time;
            if (!sensors::valid_lidar_point(raw)) continue;
            const Vec p(raw.x, raw.y, raw.z);
            if (p.isZero(0) || p.squaredNorm() > 1000.f * 1000.f) continue;
            const Vec body = rotation_ * p + translation_;
            if (std::abs(body.x()) < half_length_ && std::abs(body.y()) < half_width_) continue;
            points_.push_back({body, p, raw.offset_time});
        }
        if (points_.empty()) return reject("整帧没有有效雷达回波", true);
        end_ns_ = stamp + offset;
        if (age + kFutureTolerance < offset) return reject("雷达末点时间超前", true);
        // 配对超时立即标记暂停。允许下一帧恢复，不以远处能否看到地面决定近场有效性。
        if (!window_.matched(end_ns_)) {
            pending_ = std::move(cloud);
            pair_timeout_->reset();
            return;
        }
        publish_obstacles(msg);
    }

    static Cloud::UniquePtr make_cloud(const std_msgs::msg::Header& header, std::size_t count) {
        auto msg = std::make_unique<Cloud>();
        msg->header = header;
        msg->height = 1;
        msg->point_step = 3 * sizeof(float);
        msg->is_dense = true;
        msg->data.reserve(count * msg->point_step);
        for (const char* name : {"x", "y", "z"}) {
            auto& field = msg->fields.emplace_back();
            field.name = name;
            field.offset = (msg->fields.size() - 1) * sizeof(float);
            field.datatype = sensor_msgs::msg::PointField::FLOAT32;
            field.count = 1;
        }
        return msg;
    }

    static void append(Cloud& msg, const Vec& point) {
        msg.data.resize(msg.data.size() + msg.point_step);
        std::memcpy(msg.data.data() + msg.row_step, point.data(), msg.point_step);
        msg.row_step += msg.point_step;
        ++msg.width;
    }

    void publish_obstacles(const Cloud& input) {
        const bool collision = near_output_->get_subscription_count() != 0;
        const auto& pose = window_.latest();
        ground_.begin(pose);
        if (collision) {
            near_field_.begin(pose, end_ns_, rotation_, translation_, base_height_ + translation_.z());
        } else {
            near_field_.clear();
        }
        if (!voxels_.empty()) voxels_.clear();
        Cloud::UniquePtr msg;
        // 遮挡方向止于最近的实测障碍，无障碍时才可向地面回波清除。
        struct Beam { const Point* point = nullptr; float range = 0; bool hit = false; };
        std::array<Beam, 1440> beams{};
        const bool clear = clearing_->get_subscription_count() > 0;
        if (output_->get_subscription_count()) msg = make_cloud(input.header, points_.size());
        for (const auto& point : points_) {
            Vec corrected;
            if (!window_.compensate(point.body, sample_ns_ + point.offset_ns, corrected))
                return reject("缺少帧内插值里程计", false, true);
            const float height = ground_.height(corrected);
            if (clear && height >= -0.06f && height <= max_height_) {
                const Vec delta = point.body - translation_;
                const float range = delta.head<2>().squaredNorm();
                const bool hit = height >= min_height_;
                const double angle = std::atan2(double(delta.y()), double(delta.x())) + M_PI;
                auto& beam = beams[static_cast<size_t>(angle * 720 / M_PI) % beams.size()];
                if (beam.hit ? (hit && range < beam.range) : (hit || range > beam.range))
                    beam = {&point, range, hit};
            }
            if (height < min_height_ || height > max_height_) continue;
            if (collision && !near_field_.add(corrected, height)) {
                return reject("低障碍体素超过缓存容量");
            }
            // 主障碍点云保留原雷达光心和采样时间，盲区补点由近场话题单独提供。
            if (msg && voxels_.insert(voxel_key(point.body, voxel_)).second) append(*msg, point.sensor);
        }
        near_measured_ = near_projected_ = 0;
        status_.clearance = kUnknown;
        if (collision) {
            const auto& points = near_field_.finish();
            auto cloud = make_cloud(input.header, points.size());
            cloud->header.frame_id = "base_link";
            cloud->header.stamp = rclcpp::Time(end_ns_, RCL_ROS_TIME);
            for (const auto& point : points) {
                append(*cloud, point);
                const auto gap = std::hypot(std::max(0.f, std::abs(point.x()) - half_length_),
                                            std::max(0.f, std::abs(point.y()) - half_width_));
                status_.clearance = std::fmin(status_.clearance, gap);
            }
            near_measured_ = near_field_.measured();
            near_projected_ = points.size() - near_measured_;
            near_output_->publish(std::move(cloud));
        }
        if (clear) {
            auto rays = make_cloud(input.header, beams.size());
            for (const auto& beam : beams)
                if (beam.point) append(*rays, beam.point->sensor);
            if (rays->width) clearing_->publish(std::move(rays));
        }
        if (msg) output_->publish(std::move(msg));
        status_.valid = collision || !require_near_;
        status_.recoverable = false;
        status_.near_stamp = rclcpp::Time(collision ? end_ns_ : 0, RCL_ROS_TIME);
        status_.ground_z = ground_.origin_z();
        status_.output_points = voxels_.size();
        status_.processing_ms = elapsed_ms();
        status_.reason = status_.valid ? "" : "等待碰撞监控订阅近场障碍";
        report();
    }

    const float min_height_, max_height_, half_length_, half_width_, voxel_;
    const int64_t max_age_ns_;
    const float base_height_;
    Ground ground_;
    static constexpr auto kPairWait = 100ms;  // 一帧，仍受点云最大时龄约束
    SupportWindow window_;
    NearField near_field_;
    const bool require_near_;
    std::size_t near_measured_ = 0, near_projected_ = 0;
    float pair_wait_ms_ = 0;
    int64_t end_ns_ = 0;
    Cloud::ConstSharedPtr pending_;
    Eigen::Matrix3f rotation_ = Eigen::Matrix3f::Identity();
    Vec translation_ = Vec::Zero();
    bool has_transform_ = false, conflict_ = false;
    int64_t sample_ns_ = 0, last_seen_ns_ = 0;
    Steady::time_point received_{}, last_debug_{}, last_report_{}, last_diagnostic_{};
    Status status_;
    std::vector<Point> points_;
    std::unordered_set<uint64_t> voxels_;
    rclcpp::TimerBase::SharedPtr timer_, pair_timeout_;
    rclcpp::Subscription<Cloud>::SharedPtr input_;
    rclcpp::Subscription<Odometry>::SharedPtr odometry_;
    rclcpp::Subscription<Transforms>::SharedPtr fixed_;
    rclcpp::Publisher<Cloud>::SharedPtr output_, clearing_, near_output_, debug_;
    rclcpp::Publisher<Status>::SharedPtr status_pub_;
    rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_;
};
}  // namespace cloud_filter

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<cloud_filter::CloudFilter>());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("cloud_filter"), "SEN-003 障碍点云过滤无法运行，%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return 0;
}
