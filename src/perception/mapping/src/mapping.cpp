#include "grid.hpp"
#include <std_srvs/srv/trigger.hpp>
#include <iomanip>
#include <iostream>
#include "registration/observation.hpp"


#include <pluginlib/class_loader.hpp>
#include <nav_interfaces/msg/odometry_status.hpp>
#include <openssl/evp.h>
#include <rclcpp/rclcpp.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <climits>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <thread>
#include <fcntl.h>
#include <unistd.h>

namespace mapping {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using registration::Observation;
using registration::Odometry;
using registration::CloudMsg;
using OdomStatus = nav_interfaces::msg::OdometryStatus;

namespace {
std::string sha256(const fs::path& path) {
  std::ifstream input(path, std::ios::binary);
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  if (!input || !ctx || EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) != 1)
    throw std::runtime_error("无法初始化文件摘要 " + path.string());
  std::array<char, 65536> buffer;
  while (input) {
    input.read(buffer.data(), buffer.size());
    if (EVP_DigestUpdate(ctx.get(), buffer.data(), input.gcount()) != 1)
      throw std::runtime_error("无法计算文件摘要 " + path.string());
  }
  std::array<unsigned char, 32> digest;
  unsigned int length = 0;
  if (!input.eof() || EVP_DigestFinal_ex(ctx.get(), digest.data(), &length) != 1 || length != digest.size())
    throw std::runtime_error("文件摘要读取失败 " + path.string());
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (auto value : digest) out << std::setw(2) << static_cast<unsigned int>(value);
  return out.str();
}

void save_cloud(const fs::path& dir, const Points& points) {
  std::ofstream out;
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.open(dir / "global_map.pcd", std::ios::binary);
  out << "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH "
      << points.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << points.size() << "\nDATA binary\n";
  for (const auto& point : points) out.write(reinterpret_cast<const char*>(point.data()), 12);
  out.close();
}

void save_trajectory(const fs::path& file, const std::vector<Frame>& frames, bool optimized) {
  std::ofstream out;
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.open(file);
  out << "# stamp x y z qx qy qz qw\n" << std::fixed << std::setprecision(9);
  for (const auto& frame : frames) {
    const auto& pose = optimized ? frame.optimized : frame.odom;
    const auto q = Eigen::Quaterniond(pose.linear()).normalized();
    out << frame.stamp / 1000000000 << '.' << std::setw(9) << std::setfill('0')
        << frame.stamp % 1000000000 << ' ' << pose.translation().transpose() << ' '
        << q.coeffs().transpose() << '\n';
  }
  out.close();
}

}  // namespace

class Mapping final : public rclcpp::Node {
public:
  Mapping() : Node("mapping") {
    output_ = declare_parameter<std::string>("output", "");
    if (!output_.is_absolute() || fs::exists(output_))
      throw std::invalid_argument("地图输出必须是未使用的绝对路径");
    const auto loop = declare_parameter<std::string>("loop", "scan_context");
    const auto calibration = declare_parameter<std::string>("sensors_file", "");
    metadata_["odometry"] = "dalio";
    metadata_["frame_id"] = "map";
    metadata_["calibration"] = YAML::LoadFile(calibration);
    metadata_["loop"] = loop;
    metadata_["optimizer"] = "GTSAM iSAM2";
    metadata_["registration"] = "small_gicp";
    grid_.resolution = number("grid.resolution");
    grid_.radius = number("grid.radius");
    grid_.base_height = number("grid.base_height");
    grid_.min_height = number("grid.min_height");
    grid_.max_height = number("grid.max_height");
    grid_.half_length = number("grid.half_length");
    grid_.half_width = number("grid.half_width");
    grid_.lidar << number("grid.lidar_x"), number("grid.lidar_y"), number("grid.lidar_z");
    if (!(grid_.resolution >= .02 && grid_.resolution <= .2 && grid_.radius > 1 &&
          grid_.radius <= 40 && grid_.max_height > grid_.min_height))
      throw std::invalid_argument("无效栅格参数");
    Settings cfg;
    cfg.distance = number("keyframe.min_distance_m");
    cfg.angle = number("keyframe.min_angle_rad");
    cfg.interval = number("keyframe.min_interval_sec");
    cfg.leaf = number("keyframe.leaf_m");
    cfg.limit = integer("keyframe.limit");
    cfg.neighbors = integer("loop.neighbors");
    cfg.loop_interval = number("loop.min_interval_sec");
    cfg.candidates = integer("loop.max_candidates");
    cfg.max_correction = number("loop.max_correction_m");
    cfg.max_rotation = number("loop.max_rotation_rad");
    cfg.sigma = number("graph.loop_sigma");
    cfg.fitness_scale = number("graph.fitness_scale");
    cfg.noise = {number("graph.odom_rotation"), number("graph.odom_translation"),
                 number("graph.prior_rotation"), number("graph.prior_translation")};
    cfg.map_leaf = number("map.leaf_m");
    cfg.z_min = number("map.z_min");
    cfg.z_max = number("map.z_max");
    map_period_ = number("map.publish_period_sec");
    cfg.registration = {number("loop.leaf_m"), number("loop.correspondence_m"), number("loop.overlap_m"),
                        number("loop.min_overlap"), number("loop.max_mse"), integer("loop.min_points"),
                        integer("loop.max_iterations"), integer("loop.threads")};
    cfg.validate();
    if (map_period_ <= 0. || !std::isfinite(map_period_)) throw std::invalid_argument("地图更新周期无效");
    if (loop != "off") {
      loader_ = std::make_unique<Loader>("loop_closure_api", "loop_closure::Detector");
      detector_ = loader_->createSharedInstance(loop);
      detector_->configure({integer("detector.exclude_recent"), integer("detector.candidates"),
                             number("detector.max_distance"), number("detector.radius_m"),
                             number("detector.sensor_height_m"), cfg.limit});
    }
    builder_ = std::make_unique<Builder>(cfg, detector_.get());
    start_live();
    save_service_ = create_service<Save>("/mapping/save",
      [this](const Save::Request::SharedPtr, Save::Response::SharedPtr response) {
        try {
          save();
          response->success = true;
          response->message = output_.string();
        } catch (const std::exception& e) {
          response->success = false;
          response->message = e.what();
        }
      });
  }

  ~Mapping() override { stop(); }
  void finish() {
    stop();
    if (failure_) std::rethrow_exception(failure_);
    if (!saved_) save();
  }

  void save() {
    std::lock_guard<std::mutex> graph_lock(graph_mutex_);
    if (saved_) throw std::runtime_error("本次地图已保存，避免覆盖");
    const auto& frames = builder_->frames();
    if (frames.empty()) throw std::runtime_error("没有有效同刻配对，拒绝保存空地图");
    const auto map = builder_->map();
    if (map.empty()) throw std::runtime_error("地图为空，请检查裁剪范围和输入点云");
    const auto& stats = builder_->stats;
    metadata_["version"] = 1;
    metadata_["points"] = map.size();
    metadata_["pairs"] = pairs_.paired;
    metadata_["unmatched"] = pairs_.pending() + pairs_.dropped;
    metadata_["queue_peak"] = pairs_.peak;
    metadata_["overruns"] = dropped_;
    metadata_["keyframes"] = frames.size();
    metadata_["loop_candidates"] = stats.candidates;
    metadata_["registration_attempts"] = stats.attempts;
    metadata_["accepted_loops"] = stats.accepted;
    metadata_["rejected"] = stats.rejected;
    metadata_["registration_ms"] = stats.registration_ms;
    metadata_["duration_s"] = std::chrono::duration<double>(Clock::now() - started_).count();
    double sum_sq = 0., peak = 0.;
    for (const auto& f : frames) {
      const double change = (f.odom.translation() - f.optimized.translation()).norm();
      sum_sq += change * change;
      peak = std::max(peak, change);
    }
    metadata_["pose_change_rmse_m"] = std::sqrt(sum_sq / frames.size());
    metadata_["pose_change_max_m"] = peak;
    const auto staging = output_.parent_path() /
        ("." + output_.filename().string() + ".partial-" + std::to_string(getpid()));
    fs::create_directories(output_.parent_path());
    if (!fs::create_directory(staging)) throw std::runtime_error("临时地图目录已被占用");
    save_cloud(staging, map);
    save_grid(staging, grid_.render(frames));
    metadata_["sha256"] = sha256(staging / "global_map.pcd");
    save_trajectory(staging / "optimized_poses.txt", frames, true);
    save_trajectory(staging / "odometry_poses.txt", frames, false);
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(staging / "metadata.yaml");
    out << metadata_ << "\n";
    out.close();
    // 同目录一次发布。RENAME_NOREPLACE 防止并发保存覆盖先完成的地图。
    if (renameat2(AT_FDCWD, staging.c_str(), AT_FDCWD, output_.c_str(), RENAME_NOREPLACE) != 0)
      throw std::system_error(errno, std::generic_category(), "地图目录发布失败");
    saved_ = true;
    std::cout << "建图完成　" << pairs_.paired << " 对，" << frames.size() << " 个关键帧，"
              << stats.accepted << " 条回环，" << map.size() << " 个地图点　" << output_ << std::endl;
  }

private:
  using Loader = pluginlib::ClassLoader<loop_closure::Detector>;
  double number(const std::string& key) {
    const auto value = declare_parameter(key, rclcpp::ParameterType::PARAMETER_DOUBLE).get<double>();
    metadata_["parameters"][key] = value;
    return value;
  }
  int integer(const std::string& key) {
    const auto value = declare_parameter(key, rclcpp::ParameterType::PARAMETER_INTEGER).get<int64_t>();
    if (value < 0 || value > INT_MAX) throw std::invalid_argument("整数超出范围 " + key);
    metadata_["parameters"][key] = value;
    return static_cast<int>(value);
  }

  void process(const Observation& pair) {
    if (last_processed_ && (pair.stamp <= last_processed_ || pair.stamp - last_processed_ > 500000000))
      throw std::runtime_error("配对采样时刻回退、重复或间隔超过 0.5 s，请选择连续段重新建图");
    last_processed_ = pair.stamp;
    std::lock_guard<std::mutex> graph_lock(graph_mutex_);
    const auto pose = registration::to_pose(*pair.odom);
    if (!builder_->needed(pair.stamp, pose)) return;
    builder_->add(pair.stamp, pose, registration::xyz(*pair.cloud));
    {
      std::lock_guard<std::mutex> lock(mutex_);
      transform_ = builder_->correction();
      dirty_ = true;
    }
  }

  // 每一路各自递增，允许跨话题先后到达。只检查已配对的时刻会漏掉缓存中的回退。
  template<class T> std::optional<Observation> pair_sample(T msg, int64_t& previous) {
    const auto stamp = registration::stamp_ns(msg->header.stamp);
    if (stamp <= previous)
      throw std::runtime_error("建图观测采样时刻重复或回退，请选择连续段重新建图");
    previous = stamp;
    return pairs_.add(std::move(msg));
  }

  template<class T> void receive(T msg, int64_t& previous) {
    auto pair = pair_sample(std::move(msg), previous);
    if (!pair) return;
    last_pair_ = pair->stamp;
    last_received_ = now().nanoseconds();
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.size() == 12) {
      queue_.pop_front();
      ++dropped_;
    }
    queue_.push_back(std::move(*pair));
    pending_.notify_one();
  }

  void start_live() {
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    grid_pub_ = create_publisher<Grid>("/map", rclcpp::QoS(1).transient_local());
    map_pub_ = create_publisher<CloudMsg>("/mapping/global_map", rclcpp::QoS(1).transient_local());
    const auto qos = rclcpp::SensorDataQoS().keep_last(12);
    odom_sub_ = create_subscription<Odometry>("/odom", qos, [this](Odometry::ConstSharedPtr msg) {
      receive(std::move(msg), last_odom_);
    });
    cloud_sub_ = create_subscription<CloudMsg>("/odometry/cloud_body", qos, [this](CloudMsg::ConstSharedPtr msg) {
      receive(std::move(msg), last_cloud_);
    });
    status_sub_ = create_subscription<OdomStatus>("/odometry/status", 5, [this](OdomStatus::ConstSharedPtr msg) {
      if (!last_pair_ || msg->state != OdomStatus::INITIALIZING ||
          registration::stamp_ns(msg->last_valid_stamp) != 0) return;
      const auto sample = registration::stamp_ns(msg->sample_stamp);
      const auto stamp = registration::stamp_ns(msg->header.stamp);
      if ((sample ? sample > last_pair_ : stamp > last_received_) && stamp > 0 && stamp <= now().nanoseconds())
        throw std::runtime_error("里程计已重置，禁止跨原点建图，请选择连续段重新建图");
    });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
      const auto t = now();
      std::lock_guard<std::mutex> lock(mutex_);
      if (!failure_ && t.nanoseconds() < last_tf_) {
        failure_ = std::make_exception_ptr(std::runtime_error("建图时钟回退，禁止混合两个时间段"));
      }
      if (failure_) { rclcpp::shutdown(); return; }
      if (transform_ && t.nanoseconds() > last_tf_) {
        tf_->sendTransform(registration::map_tf(*transform_, t));
        last_tf_ = t.nanoseconds();
      }
      if (dirty_ &&
          (t.nanoseconds() - last_map_) * 1.e-9 >= map_period_) {
        publish_map_ = true;
        last_map_ = t.nanoseconds();
        pending_.notify_one();
      }
    });
    worker_ = std::thread([this]() {
      try {
        while (true) {
          std::unique_lock<std::mutex> lock(mutex_);
          pending_.wait(lock, [this] { return stopping_ || !queue_.empty() || publish_map_; });
          if (queue_.empty() && stopping_) break;
          if (!queue_.empty()) {
            auto pair = std::move(queue_.front());
            queue_.pop_front();
            lock.unlock();
            process(pair);
          } else if (publish_map_) {
            publish_map_ = dirty_ = false;
            lock.unlock();
            std::lock_guard<std::mutex> graph_lock(graph_mutex_);
            auto grid = grid_.render(builder_->frames());
            grid.header.stamp = now();
            grid.info.map_load_time = grid.header.stamp;
            if (rclcpp::ok()) grid_pub_->publish(grid);
            if (rclcpp::ok())
              map_pub_->publish(registration::map_message(builder_->map(), now()));
          }
        }
      } catch (...) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!failure_) failure_ = std::current_exception();
      }
    });
  }

  void stop() {
    if (!worker_.joinable()) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    pending_.notify_all();
    worker_.join();
  }

  Clock::time_point started_ = Clock::now();
  fs::path output_;
  using Save = std_srvs::srv::Trigger;
  rclcpp::Service<Save>::SharedPtr save_service_;
  rclcpp::Publisher<Grid>::SharedPtr grid_pub_;
  Projection grid_;
  std::mutex graph_mutex_;
  bool saved_ = false;
  YAML::Node metadata_;
  std::unique_ptr<Loader> loader_;
  std::shared_ptr<loop_closure::Detector> detector_;
  std::unique_ptr<Builder> builder_;
  registration::PairBuffer pairs_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<CloudMsg>::SharedPtr map_pub_;
  rclcpp::Subscription<CloudMsg>::SharedPtr cloud_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<OdomStatus>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable pending_;
  std::deque<Observation> queue_;
  std::optional<Pose> transform_;
  std::exception_ptr failure_;
  bool stopping_ = false, publish_map_ = false, dirty_ = false;
  int64_t last_tf_ = 0, last_map_ = 0;
  int64_t last_processed_ = 0, last_pair_ = 0, last_received_ = 0;
  int64_t last_odom_ = 0, last_cloud_ = 0;
  double map_period_ = 2.;
  std::size_t dropped_ = 0;
};
}  // namespace mapping

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<mapping::Mapping>();
    rclcpp::spin(node);
    node->finish();
  } catch (const std::exception& e) {
    std::cerr << "MAP-001 建图失败，请检查输入与输出目录　" << e.what() << std::endl;
    code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return code;
}
