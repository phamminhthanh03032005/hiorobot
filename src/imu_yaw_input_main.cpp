#include "hiorobot/imu_yaw_input.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hiorobot::ImuYawInput>());
  rclcpp::shutdown();
  return 0;
}
