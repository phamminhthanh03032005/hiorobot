#include "hiorobot/imu_yaw_input.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace hiorobot
{
ImuYawInput::ImuYawInput(const rclcpp::NodeOptions & options)
: Node("imu_yaw_input", options),
  projection_(static_cast<size_t>(declare_parameter("calibration_samples", 150)),
    declare_parameter("variance_floor", 0.0004))
{
  pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/ekf", rclcpp::SensorDataQoS());
  ready_pub_ = create_publisher<std_msgs::msg::Bool>("/imu/ready", rclcpp::QoS(1).transient_local());
  std_msgs::msg::Bool initial;
  ready_pub_->publish(initial);
  joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      const std::array<std::string, 4> names{
        "front_left_wheel_joint", "front_right_wheel_joint",
        "rear_left_wheel_joint", "rear_right_wheel_joint"};
      wheels_stopped_ = msg->name.size() == msg->velocity.size();
      for (const auto & name : names) {
        const auto it = std::find(msg->name.begin(), msg->name.end(), name);
        if (it == msg->name.end()) {wheels_stopped_ = false; break;}
        const auto index = static_cast<size_t>(it - msg->name.begin());
        if (index >= msg->velocity.size() || !std::isfinite(msg->velocity[index]) ||
          std::abs(msg->velocity[index]) > 0.05)
        {wheels_stopped_ = false; break;}
      }
      joint_stamp_ns_ = rclcpp::Time(msg->header.stamp).nanoseconds();
    });
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/imu/data_raw", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::Imu::SharedPtr msg) {receive_imu(msg);});
  timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      if (now().nanoseconds() - imu_stamp_ns_ > 500000000) {set_ready(false);}
    });
  RCLCPP_INFO(get_logger(), "Keep all wheels stopped on level ground for IMU calibration (~5 s).");
}

void ImuYawInput::set_ready(bool value)
{
  if (ready_ == value) {return;}
  ready_ = value;
  std_msgs::msg::Bool msg;
  msg.data = value;
  ready_pub_->publish(msg);
}

void ImuYawInput::receive_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  const auto stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
  const auto time_ns = now().nanoseconds();
  if (stamp_ns <= imu_stamp_ns_ || time_ns - stamp_ns > 500000000 ||
    stamp_ns - time_ns > 50000000 || msg->header.frame_id != "imu_sensor_frame")
  {return;}
  const YawProjection::Vector gyro{
    msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
  const YawProjection::Vector acc{
    msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z};
  if (!std::all_of(gyro.begin(), gyro.end(), [](double v) {return std::isfinite(v);}) ||
    !std::all_of(acc.begin(), acc.end(), [](double v) {return std::isfinite(v);}) ||
    msg->angular_velocity_covariance[0] < 0 || msg->linear_acceleration_covariance[0] < 0)
  {return;}
  imu_stamp_ns_ = stamp_ns;
  if (!projection_.ready()) {
    const bool stationary = wheels_stopped_ && joint_stamp_ns_ > 0 &&
      std::abs(time_ns - joint_stamp_ns_) < 500000000;
    if (!projection_.calibrate(gyro, acc, stationary)) {return;}
    const auto & up = projection_.up();
    RCLCPP_INFO(get_logger(), "IMU ready: up=[%.3f, %.3f, %.3f], yaw variance=%.6f",
      up[0], up[1], up[2], projection_.variance());
  }
  sensor_msgs::msg::Imu out;
  out.header = msg->header;
  out.header.frame_id = "base_link";
  out.orientation.w = 1.0;
  out.orientation_covariance[0] = -1;
  out.linear_acceleration_covariance[0] = -1;
  out.angular_velocity.z = projection_.yaw_rate(gyro);
  out.angular_velocity_covariance[0] = 1e6;
  out.angular_velocity_covariance[4] = 1e6;
  out.angular_velocity_covariance[8] = projection_.variance();
  pub_->publish(out);
  set_ready(true);
}
}  // namespace hiorobot
