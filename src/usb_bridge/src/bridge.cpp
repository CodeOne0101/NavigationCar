#include "protocol.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#include <algorithm>
#include <chrono>
#include <deque>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using Twist = geometry_msgs::msg::Twist;
using Grant = std_msgs::msg::UInt16;
using usb::Status;

class Bridge final : public rclcpp::Node {
 public:
  Bridge() : Node("usb_bridge") {
    port_ = declare_parameter<std::string>("port", "");
    max_v_ = declare_parameter("max_speed", 0.3);
    max_w_ = declare_parameter("max_yaw_rate", 0.5);
    if (port_.empty() || !(max_v_ > 0 && max_v_ < 32 && max_w_ > 0 && max_w_ < 32))
      throw std::invalid_argument("请指定 USB 串口和有效速度上限");
    status_pub_ = create_publisher<Status>("/chassis/status", 1);
    velocity_ = create_subscription<Twist>("/cmd_vel", 1, [this](Twist::ConstSharedPtr msg) {
      if (!grant_) return;
      const double x = msg->linear.x, y = msg->linear.y, w = msg->angular.z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(w) ||
          std::max({std::abs(x),std::abs(y),std::abs(w)}) > 32.767) {
        release("非法速度");
        return;
      }
      const double scale = std::max({1., std::hypot(x,y)/max_v_, std::abs(w)/max_w_});
      cmd_.linear.x = x/scale;
      cmd_.linear.y = y/scale;
      cmd_.angular.z = w/scale;
      velocity_time_ = Clock::now();
    });
    request_ = create_subscription<Grant>("/mission/grant", 1, [this](Grant::ConstSharedPtr msg) {
      const auto t = Clock::now();
      if (!msg->data || msg->data != status_.grant) {
        release("任务结束或撤销");
        return;
      }
      if (!valid(status_) || msg->data == blocked_ || t - last_state_ >= 200ms) return;
      if (!grant_) {
        if (status_.flags & 2) return;
        grant_ = msg->data;
        ack_time_ = t;
        next_tx_ = t;
        cmd_ = Twist{};
        velocity_time_ = t;
      }
      heartbeat_ = t;
    });
    timer_ = create_wall_timer(5ms, [this] { update(); });
  }

  ~Bridge() override {
    release("节点退出");
    disconnect();
  }

 private:
  bool valid(const Status& s) const {
    // 本地使能版的 bit0 固定为零，bit1 必须等到零速帧被确认后才可使用。
    return s.mode == 2 && s.grant && s.motors == 0x0f && !s.fault;
  }

  void connect() {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    termios attrs{};
    if (fd_ < 0 || tcgetattr(fd_, &attrs) || ioctl(fd_, TIOCEXCL)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "串口 %s 暂不可用", port_.c_str());
      disconnect();
      return;
    }
    cfmakeraw(&attrs);
    attrs.c_cflag |= CLOCAL | CREAD;
    attrs.c_cflag &= ~CRTSCTS;
    cfsetspeed(&attrs, B115200);
    if (tcsetattr(fd_, TCSANOW, &attrs) || tcflush(fd_, TCIOFLUSH)) {
      disconnect();
      return;
    }
    RCLCPP_INFO(get_logger(), "已连接 %s，等候底盘状态和新任务", port_.c_str());
  }

  void disconnect() {
    if (fd_ >= 0) {
      ioctl(fd_, TIOCNXCL);
      ::close(fd_);
    }
    fd_ = -1;
    decoder_ = {};
    status_ = Status{};
    last_state_ = {};
    retry_ = Clock::now()+1s;
  }

  bool send(const usb::Frame& f) {
    return fd_ >= 0 && ::write(fd_, f.data(), f.size()) == ssize_t(f.size());
  }

  void sendRelease() {
    send(usb::command(++seq_, blocked_, false));
    next_tx_ = Clock::now() + 200ms;
  }

  void release(const char* reason) {
    if (!grant_) return;
    blocked_ = grant_;
    if (status_.grant == grant_ && status_.mode == 2) sendRelease();
    grant_ = 0;
    ready_ = false;
    sent_.clear();
    cmd_ = Twist{};
    RCLCPP_INFO(get_logger(), "撤销底盘控制，%s", reason);
  }

  void receive(Status s) {
    const auto t = Clock::now();
    if (last_state_ != Time{} && !usb::newer(s.seq, status_.seq)) return;
    last_state_ = t;
    status_ = s;
    if (grant_ && (!valid(s) || s.grant != grant_ || (ready_ && !(s.flags & 2))))
      release("控制权变化或底盘异常");
    // 首轮握手和释放帧都丢失时，C 板还未启动指令看门狗。只补发旧号的零速释放帧。
    if (s.grant != blocked_) blocked_ = 0;
    if (blocked_ && !grant_ && valid(s) && !(s.flags & 2) && t >= next_tx_) sendRelease();
    if (grant_ && (s.flags & 2)) {
      // 仅承认本次会话实际发过、尚未确认的序号。首个确认之前所有包均为零速。
      auto ack = std::find(sent_.begin(), sent_.end(), s.ack);
      if (ack != sent_.end()) {
        sent_.erase(sent_.begin(), std::next(ack));
        ack_time_ = t;
        if (!ready_) {
          ready_ = true;
          cmd_ = Twist{};
          velocity_time_ = t;
        }
      }
    }
    s.ready = ready_;
    s.header.stamp = now();
    s.header.frame_id = "base_link";
    status_pub_->publish(s);
  }

  void update() {
    const auto t = Clock::now();
    if (fd_ < 0) {
      if (t >= retry_) connect();
      return;
    }
    if (last_state_ != Time{} && t - last_state_ >= 200ms) {
      release("状态帧超时");
      disconnect();
      return;
    }
    if (grant_ && (t - ack_time_ >= 200ms || t - heartbeat_ >= 150ms ||
                   t - velocity_time_ >= 150ms)) release("任务、速度或指令确认超时");
    uint8_t buffer[512];
    const auto n = ::read(fd_, buffer, sizeof(buffer));
    if (n > 0) decoder_.feed(buffer, n, [this](Status s) { receive(s); });
    else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
      release("USB 断连");
      disconnect();
      return;
    }
    if (!grant_ || t < next_tx_) return;
    // 防止误开普通 teleop 后直接向 /cmd_vel 混入绕过近场保护的速度。
    if (velocity_->get_publisher_count() > 1 || request_->get_publisher_count() > 1) {
      release("速度或授权话题存在多个发布者");
      return;
    }
    next_tx_ = t+50ms;
    const Twist v = ready_ && t-velocity_time_ < 100ms ? cmd_ : Twist{};
    if (!send(usb::command(++seq_, grant_, true, v.linear.x, v.linear.y, v.angular.z))) {
      release("串口写入失败");
      disconnect();
      return;
    }
    sent_.push_back(seq_);
  }

  int fd_ = -1;
  std::string port_;
  double max_v_, max_w_;
  uint16_t seq_ = 0, grant_ = 0, blocked_ = 0;
  bool ready_ = false;
  Time retry_, last_state_, ack_time_, heartbeat_, next_tx_, velocity_time_;
  Status status_;
  Twist cmd_;
  usb::Decoder decoder_;
  std::deque<uint16_t> sent_;
  rclcpp::Subscription<Twist>::SharedPtr velocity_;
  rclcpp::Subscription<Grant>::SharedPtr request_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Bridge>());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("usb_bridge"), "%s", e.what());
    return 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
