#ifndef HIOROBOT__MOTION_TELEMETRY_HPP_
#define HIOROBOT__MOTION_TELEMETRY_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>

#include "nlohmann/json_fwd.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/range.hpp"

namespace hiorobot
{

// Dung cung luong JSON voi motor; khong mo them cong serial.
// update() chi cache; timer tren executor ROS moi tao va publish message.
class MotionTelemetry : public std::enable_shared_from_this<MotionTelemetry>
{
public:
  static std::shared_ptr<MotionTelemetry> create(
    const rclcpp::Node::SharedPtr & node, double max_age);
  void update(const nlohmann::json & packet);
  void reset();

private:
  using Clock = std::chrono::steady_clock;
  struct Sample
  {
    std::array<double, 3> gyro{}, acceleration{};
    double yaw_rate{}, range{}, range_age{};
    bool imu_valid{false}, range_valid{false};
    uint64_t sequence{}, range_sequence{};
    int64_t stamp_ns{};
    Clock::time_point received{};
  };

  MotionTelemetry(const rclcpp::Node::SharedPtr & node, double max_age);
  void publish();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_, raw_imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_;
  Sample sample_;
  double max_age_;
  uint64_t next_sequence_{0}, published_sequence_{0}, published_range_sequence_{0};
  bool range_seen_{false};
};

}  // namespace hiorobot
#endif  // HIOROBOT__MOTION_TELEMETRY_HPP_
