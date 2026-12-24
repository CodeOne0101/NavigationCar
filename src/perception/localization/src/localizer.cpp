#include "matcher.hpp"
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_interfaces/msg/localization_status.hpp>
#include <nav_interfaces/msg/odometry_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <climits>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <mutex>
#include <thread>

namespace localization {
using Status = nav_interfaces::msg::LocalizationStatus;
using OdomStatus = nav_interfaces::msg::OdometryStatus;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;

class Localizer final : public rclcpp::Node {
  struct Job {
    std::vector<Observation> scans;
    Pose map_to_odom;
    uint64_t epoch;
    bool confirmed;
  };

public:
  Localizer() : Node("localizer") {
    auto number = [this](const char* key) {
      auto x = declare_parameter(key, rclcpp::ParameterType::PARAMETER_DOUBLE).get<double>();
      if (!std::isfinite(x)) throw std::invalid_argument(std::string("非有限参数 ") + key);
      return x;
    };
    auto integer = [this](const char* key) -> int {
      const auto x = declare_parameter(key, rclcpp::ParameterType::PARAMETER_INTEGER).get<int64_t>();
      if (x < 0 || x > INT_MAX) throw std::invalid_argument(std::string("整数超出范围 ") + key);
      return static_cast<int>(x);
    };
    simulation_ = get_parameter("use_sim_time").as_bool();
    const auto path = declare_parameter<std::string>("map_file", "");
    if (!std::filesystem::is_regular_file(path))
      throw std::invalid_argument("MAP-002 必须指定可读的先验地图文件");
    initial_.translation() << number("initial_pose.x"), number("initial_pose.y"), number("initial_pose.z");
    initial_.linear() = Eigen::AngleAxisd(number("initial_pose.yaw"), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const auto window = number("submap_sec"), period = number("match_period_sec"), age = number("max_age_sec");
    required_ = integer("required_matches");
    if (window <= 0. || window > 3. || period < .05 || age <= period || age > 1.5 ||
        required_ < 2 || required_ > 20) throw std::invalid_argument("子图、定位有效期或连续确认次数无效");
    window_ns_ = std::llround(window * 1.e9);
    period_ns_ = std::llround(period * 1.e9);
    expiry_ns_ = std::llround(age * 1.e9);
    Options cfg;
    cfg.radius = number("radius_m"); cfg.reindex = number("reindex_distance_m");
    cfg.alpha = number("smoothing.alpha"); cfg.xy_step = number("smoothing.xy_step_m");
    cfg.z_step = number("smoothing.z_step_m"); cfg.rotation_step = number("smoothing.rotation_step_rad");
    cfg.initial_z = number("correction.initial_z_m");
    cfg.initial_search = number("initial_search_m");
    cfg.correction = {number("correction.xy_m"), number("correction.z_m"),
                      number("correction.yaw_rad"), number("correction.tilt_rad")};
    cfg.consistency = {number("consistency.xy_m"), number("consistency.z_m"),
                       number("consistency.yaw_rad"), number("consistency.tilt_rad")};
    cfg.registration = {number("registration.leaf_m"), number("registration.correspondence_m"),
                        number("registration.overlap_m"), number("registration.min_overlap"),
                        number("registration.max_mse"), integer("registration.min_points"),
                        integer("registration.max_iterations"), integer("registration.threads")};
    consistency_ = cfg.consistency;
    auto prior = load_map(path);
    // 仅查看模式构建一次地图消息。持久化 QoS 供后进入的 RViz 读取，比赛不产生拷贝。
    if (declare_parameter("publish_prior", false)) {
      prior_pub_ = create_publisher<registration::CloudMsg>("/localization/prior", rclcpp::QoS(1).transient_local());
      prior_pub_->publish(registration::map_message(prior, now()));
    }
    matcher_ = std::make_unique<Matcher>(cfg, std::move(prior));
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    status_.header.frame_id = "map";
    status_.reason = "等待同刻里程计和机体点云";
    status_pub_ = create_publisher<Status>("/localization/status", 1);
    diag_pub_ = create_publisher<Diagnostics>("/diagnostics/localization", 2);
    const auto qos = rclcpp::SensorDataQoS().keep_last(12);
    odom_ = create_subscription<registration::Odometry>("/odom", qos,
      [this](registration::Odometry::ConstSharedPtr value) { accept(std::move(value)); });
    cloud_ = create_subscription<registration::CloudMsg>("/odometry/cloud_body", qos,
      [this](registration::CloudMsg::ConstSharedPtr value) { accept(std::move(value)); });
    // 历史配对包无需状态话题。在线前端可能在 ROS 时间仍递增时重建里程计原点。
    odom_status_ = create_subscription<OdomStatus>("/odometry/status", 5,
      [this](OdomStatus::ConstSharedPtr msg) {
        if (msg->state != OdomStatus::INITIALIZING || registration::stamp_ns(msg->last_valid_stamp) != 0)
          return;
        std::lock_guard<std::mutex> lock(mutex_);
        const auto sample = registration::stamp_ns(msg->sample_stamp);
        const auto stamp = registration::stamp_ns(msg->header.stamp);
        if (transform_ && (sample ? sample > last_observation_ : stamp > last_received_) &&
            stamp > 0 && stamp <= now().nanoseconds())
          reset_origin("里程计重新初始化，等待新的连续观测", last_observation_);
      });
    initial_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 1, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
        if (msg->header.frame_id != "map") return;
        const auto& p = msg->pose.pose.position;
        const auto& r = msg->pose.pose.orientation;
        Eigen::Quaterniond q(r.w, r.x, r.y, r.z);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !q.coeffs().allFinite() ||
            std::abs(q.norm() - 1.) > 1e-2) return;
        std::lock_guard<std::mutex> lock(mutex_);
        initial_.translation().head<2>() << p.x, p.y;
        initial_.linear() = q.normalized().toRotationMatrix();
        reset_origin("RViz 设置了初始位姿，等待重新配准", last_observation_);
      });
    // 接收与短定时器在同一互斥组。除首帧检查外，解包、索引和配准均由后台线程负责。
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { publish(); });
    worker_ = std::thread([this] { work(); });
  }

  ~Localizer() override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    event_.notify_one();
    if (worker_.joinable()) worker_.join();
  }

private:
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;

  void clear_window() {
    ++epoch_;
    history_.clear();
    pending_.reset();
    last_candidate_.reset();
    next_job_ = 0;
    status_.consecutive_matches = 0;
  }

  void reset_origin(const char* reason, int64_t cutoff = 0) {
    clear_window();
    pairs_.reset(cutoff);
    waiting_odom_.reset();
    waiting_cloud_.reset();
    transform_.reset();
    last_valid_ = last_observation_ = last_received_ = 0;
    if (!cutoff) last_tf_ = 0;
    status_ = Status();
    status_.header.frame_id = "map";
    status_.reason = reason;
  }

  void check_clock(int64_t stamp) {
    if (stamp < previous_time_) reset_origin("时钟回退，重新等待同刻观测");
    previous_time_ = stamp;
    if (last_valid_ && stamp - last_valid_ > expiry_ns_ && status_.state != Status::LOST) {
      status_.state = Status::LOST;
      status_.reason = "LOC-001 最近有效配准已过期";
      clear_window();
    }
  }

  template<class T> void accept(T msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto t = now().nanoseconds();
    check_clock(t);
    drain(t);
    const auto sample = registration::stamp_ns(msg->header.stamp);
    // 不同 DDS 写入者不保证 /clock 与观测的送达顺序。每路至多留一个超前样本，
    // 必须等到 ROS 时钟追上后才允许配对，真机不接受未来时间。
    if (simulation_ && sample > t && (t == 0 || sample - t <= 150000000)) {
      if constexpr (std::is_same_v<T, registration::Odometry::ConstSharedPtr>) {
        if (waiting_odom_) ++invalid_time_;
        waiting_odom_ = std::move(msg);
      } else {
        if (waiting_cloud_) ++invalid_time_;
        waiting_cloud_ = std::move(msg);
      }
      return;
    }
    consume(std::move(msg), t);
  }

  void drain(int64_t t) {
    if (waiting_odom_ && registration::stamp_ns(waiting_odom_->header.stamp) <= t)
      consume(std::move(waiting_odom_), t);
    if (waiting_cloud_ && registration::stamp_ns(waiting_cloud_->header.stamp) <= t)
      consume(std::move(waiting_cloud_), t);
  }

  template<class T> void consume(T msg, int64_t t) {
    const auto sample = registration::stamp_ns(msg->header.stamp);
    if (sample <= 0 || sample > t || t - sample > expiry_ns_) {
      ++invalid_time_;
      return;
    }
    const auto observation = pairs_.add(std::move(msg));
    if (!observation) return;
    const auto& pair = *observation;
    if (last_observation_ && pair.stamp - last_observation_ > 500000000)
      reset_origin("观测中断，重新等待连续配准", pair.stamp);
    last_observation_ = pair.stamp;
    last_received_ = t;
    try {
      const Pose odom = registration::to_pose(*pair.odom);
      if (!transform_) {
        if (!matcher_->valid_anchor(*pair.cloud)) throw std::invalid_argument("起始帧有效点数不足");
        transform_ = initial_ * odom.inverse();
      }
    } catch (const std::invalid_argument& e) {
      clear_window();
      if (last_valid_) status_.state = Status::LOST;
      status_.reason = e.what();
      return;
    }
    if (!history_.empty() && pair.stamp - history_.back().stamp > window_ns_) clear_window();
    history_.push_back(pair);
    while (history_.size() > 64 || pair.stamp - history_.front().stamp > window_ns_ + 50000000)
      history_.pop_front();
    if (pair.stamp - history_.front().stamp < window_ns_ - 50000000 ||
        pair.stamp < next_job_) return;
    // 固定采样周期基准，避免 10 Hz 雷达的毫秒抖动累积成 2 Hz 调度漂移。
    if (!next_job_ || pair.stamp - next_job_ >= period_ns_) next_job_ = pair.stamp;
    next_job_ += period_ns_;
    if (pending_) ++replaced_;
    pending_ = Job{{history_.begin(), history_.end()}, *transform_, epoch_, confirmed()};
    event_.notify_one();
  }

  bool confirmed() const {
    return status_.state == Status::CONFIRMED || status_.state == Status::DEGRADED;
  }

  void work() {
    while (true) {
      std::unique_lock<std::mutex> lock(mutex_);
      event_.wait(lock, [this] { return stopping_ || pending_.has_value(); });
      if (stopping_) return;
      auto job = std::move(*pending_);
      pending_.reset();
      job.map_to_odom = *transform_;
      job.confirmed = confirmed();
      lock.unlock();
      Match match;
      try {
        match = matcher_->match(job.scans, job.map_to_odom, job.confirmed);
      } catch (const std::exception& e) {
        match.result.reason = e.what();
      }
      lock.lock();
      const auto current = now().nanoseconds();
      check_clock(current);
      const auto sample = job.scans.back().stamp;
      if (stopping_ || job.epoch != epoch_ || current - sample > expiry_ns_ || current < sample) {
        ++expired_jobs_;
        continue;
      }
      apply(match, sample, job.confirmed);
      if (diag_pub_->get_subscription_count()) report(match);
    }
  }

  void apply(const Match& fit, int64_t sample, bool tracking) {
    status_.sample_stamp = rclcpp::Time(sample, RCL_ROS_TIME);
    status_.processing_ms = fit.ms;
    status_.rmse = std::sqrt(fit.result.mse);
    status_.overlap = fit.result.overlap;
    if (!fit.result.valid()) {
      status_.consecutive_matches = 0;
      status_.reason = fit.result.reason;
      if (tracking) status_.state = Status::DEGRADED;
      last_candidate_.reset();
      return;
    }
    if (!tracking) {
      if (last_candidate_ && consistency_.rejects(*last_candidate_ * fit.base, fit.candidate * fit.base))
        status_.consecutive_matches = 0;
      last_candidate_ = fit.candidate;
      ++status_.consecutive_matches;
      if (status_.consecutive_matches < static_cast<uint32_t>(required_)) {
        status_.reason = "等待连续一致的配准";
        return;
      }
    } else if (status_.consecutive_matches < UINT32_MAX) {
      ++status_.consecutive_matches;
    }
    transform_ = fit.candidate;
    last_valid_ = sample;
    status_.last_valid_stamp = status_.sample_stamp;
    status_.state = Status::CONFIRMED;
    status_.reason.clear();
  }

  void publish() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto stamp = now();
    check_clock(stamp.nanoseconds());
    drain(stamp.nanoseconds());
    if (stamp.nanoseconds() <= last_tf_) return;
    last_tf_ = stamp.nanoseconds();
    if (confirmed() && transform_ && last_valid_) tf_->sendTransform(registration::map_tf(*transform_, stamp));
    status_.header.stamp = stamp;
    status_pub_->publish(status_);
  }

  void report(const Match& fit) {
    Diagnostics msg;
    msg.header.stamp = now();
    auto& d = msg.status.emplace_back();
    d.name = "localization";
    d.level = status_.state == Status::CONFIRMED ? d.OK : d.WARN;
    d.message = status_.reason.empty() ? "配准有效" : status_.reason;
    auto add = [&](const char* key, auto value) {
      auto& item = d.values.emplace_back();
      item.key = key; item.value = std::to_string(value);
    };
    add("sample_ns", registration::stamp_ns(status_.sample_stamp));
    add("last_valid_ns", last_valid_); add("state", status_.state);
    add("source_points", fit.result.source_points); add("target_points", fit.result.target_points);
    add("matched_points", fit.result.matched); add("iterations", fit.result.iterations);
    add("attempts", fit.result.attempts); add("selected", fit.result.selected);
    add("latest_points", fit.latest.points); add("latest_matched", fit.latest.matched);
    add("latest_overlap", fit.latest.overlap); add("latest_mse", fit.latest.mse);
    add("overlap", fit.result.overlap); add("mse", fit.result.mse);
    add("registration_ms", fit.result.elapsed_ms); add("processing_ms", fit.ms);
    add("dx", fit.dx); add("dy", fit.dy); add("dz", fit.dz);
    add("yaw", fit.yaw); add("tilt", fit.tilt); add("consistent", status_.consecutive_matches);
    add("index_builds", fit.index_builds); add("paired", pairs_.paired);
    add("queue_peak", pairs_.peak); add("dropped", pairs_.dropped);
    add("replaced", replaced_); add("expired_jobs", expired_jobs_); add("invalid_time", invalid_time_);
    diag_pub_->publish(msg);
  }

  bool simulation_ = false;
  registration::Odometry::ConstSharedPtr waiting_odom_;
  registration::CloudMsg::ConstSharedPtr waiting_cloud_;
  int required_ = 2;
  int64_t period_ns_, window_ns_, expiry_ns_;
  int64_t last_tf_ = 0, last_valid_ = 0, next_job_ = 0, previous_time_ = 0;
  int64_t last_observation_ = 0, last_received_ = 0;
  uint64_t epoch_ = 0, replaced_ = 0, expired_jobs_ = 0, invalid_time_ = 0;
  Limits consistency_;
  Pose initial_ = Pose::Identity();
  std::optional<Pose> transform_, last_candidate_;
  Status status_;
  std::unique_ptr<Matcher> matcher_;
  registration::PairBuffer pairs_;
  std::deque<Observation> history_;
  std::optional<Job> pending_;
  std::mutex mutex_;
  std::condition_variable event_;
  bool stopping_ = false;
  std::thread worker_;
  rclcpp::Publisher<registration::CloudMsg>::SharedPtr prior_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Publisher<Diagnostics>::SharedPtr diag_pub_;
  rclcpp::Subscription<registration::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<OdomStatus>::SharedPtr odom_status_;
  rclcpp::Subscription<registration::CloudMsg>::SharedPtr cloud_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace localization

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<localization::Localizer>());
  } catch (const std::exception& e) {
    std::cerr << "LOC-002 定位启动失败，请检查地图和初始位姿　" << e.what() << std::endl;
    result = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return result;
}
