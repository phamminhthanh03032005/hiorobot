#ifndef HIOROBOT__IMU_YAW_INPUT_HPP_
#define HIOROBOT__IMU_YAW_INPUT_HPP_

#include "hiorobot/yaw_projection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

namespace hiorobot
{
class ImuYawInput : public rclcpp::Node
{
public:
  explicit ImuYawInput(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void receive_imu(const sensor_msgs::msg::Imu::SharedPtr msg);
  void set_ready(bool value);
  YawProjection projection_;
  bool wheels_stopped_{false}, ready_{false};
  int64_t joint_stamp_ns_{0}, imu_stamp_ns_{0};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace hiorobot
#endif
