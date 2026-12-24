#include <chrono>
#include <cmath>
#include <memory>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensors/lidar_points.hpp"

using Cloud = sensor_msgs::msg::PointCloud2;
using Raw = livox_ros_driver2::msg::CustomMsg;
using Imu = sensor_msgs::msg::Imu;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;

class Mid360Adapter : public rclcpp::Node {
public:
    Mid360Adapter() : Node("mid360_adapter") {
        pub_ = create_publisher<Cloud>("/sensors/lidar/points", rclcpp::SensorDataQoS().keep_last(2));
        diag_ = create_publisher<Diagnostics>("/diagnostics/lidar", 2);
        sub_ = create_subscription<Raw>("/livox/lidar", rclcpp::SensorDataQoS().keep_last(2),
            [this](Raw::ConstSharedPtr msg) { on_cloud(*msg); });
        const auto qos = rclcpp::SensorDataQoS().keep_last(128);
        imu_pub_ = create_publisher<Imu>("/sensors/imu/data", qos);
        imu_sub_ = create_subscription<Imu>("/livox/imu", qos, [this](Imu::UniquePtr msg) {
            // 当前 Livox 驱动直传 g 和 rad/s。保留原始时钟，角速度无需缩放。
            msg->header.frame_id = "imu_link";
            msg->orientation_covariance[0] = -1.;
            msg->linear_acceleration.x *= 9.80665;
            msg->linear_acceleration.y *= 9.80665;
            msg->linear_acceleration.z *= 9.80665;
            imu_pub_->publish(std::move(msg));
        });
    }

private:
    void on_cloud(const Raw& msg) {
        if (pub_->get_subscription_count() == 0) return;
        const auto received = now();
        if ((!msg.header.frame_id.empty() && msg.header.frame_id != "mid360_frame" &&
             msg.header.frame_id != "livox_frame") ||
            msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U ||
            msg.timebase == 0 || msg.timebase != static_cast<uint64_t>(rclcpp::Time(msg.header.stamp).nanoseconds()) ||
            msg.points.empty() ||
            msg.points.size() > 1000000 || msg.points.size() != msg.point_num) {
            diagnose(msg, received, 0, "帧名、采样时间或点数无效");
            return;
        }
        auto cloud = std::make_unique<Cloud>();
        cloud->header.stamp = msg.header.stamp;
        sensors::init_cloud(*cloud, msg.points.size());
        uint32_t previous = 0;
        for (const auto& p : msg.points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                p.line > 3 || (p.tag & 0x30) >= 0x20 || p.offset_time < previous ||
                p.offset_time > 200000000U) continue;
            sensors::append_point(*cloud, {p.x, p.y, p.z, static_cast<float>(p.reflectivity),
                                           p.tag, p.line, 0, p.offset_time});
            previous = p.offset_time;
        }
        const uint32_t count = cloud->width;
        if (count > 0) {
            cloud->data.resize(cloud->row_step);
            pub_->publish(std::move(cloud));
        }
        diagnose(msg, received, count, count == 0 ? "整帧未通过质量检查" : "");
    }

    void diagnose(const Raw& msg, const rclcpp::Time& received, uint32_t kept, const std::string& reason) {
        if (diag_->get_subscription_count() == 0) return;
        const auto current = std::chrono::steady_clock::now();
        if (invalid_ == (kept == 0) && current - last_ < std::chrono::seconds(1)) return;
        invalid_ = kept == 0;
        last_ = current;
        Diagnostics out;
        out.header.stamp = received;
        auto& status = out.status.emplace_back();
        status.name = "mid360_adapter";
        status.level = invalid_ ? status.WARN : status.OK;
        status.message = invalid_ ? reason : "雷达数据有效";
        auto add = [&](const char* key, auto value) {
            auto& item = status.values.emplace_back();
            item.key = key;
            item.value = std::to_string(value);
        };
        add("sample_ns", static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL + msg.header.stamp.nanosec);
        add("received_ns", received.nanoseconds());
        add("input_points", msg.points.size());
        add("output_points", kept);
        diag_->publish(out);
    }

    bool invalid_ = false;
    std::chrono::steady_clock::time_point last_{};
    rclcpp::Subscription<Raw>::SharedPtr sub_;
    rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<Cloud>::SharedPtr pub_;
    rclcpp::Publisher<Diagnostics>::SharedPtr diag_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Mid360Adapter>());
    rclcpp::shutdown();
    return 0;
}
