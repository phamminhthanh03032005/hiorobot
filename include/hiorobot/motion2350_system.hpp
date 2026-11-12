#ifndef HIOROBOT__MOTION2350_SYSTEM_HPP_
#define HIOROBOT__MOTION2350_SYSTEM_HPP_

#include <array>
#include <chrono>
#include <memory>
#include <string>

#include "hardware_interface/system_interface.hpp"

namespace hiorobot
{
class MotionTelemetry;

// Driver ROS 2 tren Pi. PI/PWM van chay trong code.py tren Motion.
class Motion2350System : public hardware_interface::SystemInterface
{
public:
  ~Motion2350System() override;
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  using Clock = std::chrono::steady_clock;
  // Thu tu USB: M1=LF, M2=RF, M3=LB, M4=RB. Khong phu thuoc thu tu XML.
  const std::array<std::string, 4> joints_{
    "front_left_wheel_joint", "front_right_wheel_joint",
    "rear_left_wheel_joint", "rear_right_wheel_joint"};
  std::array<double, 4> position_{}, velocity_{}, origin_{};
  std::string device_, buffer_, error_;
  double feedback_timeout_{0.5}, startup_timeout_{8.0}, wheel_speed_limit_{3.0};
  int fd_{-1};
  bool active_{false};
  bool firmware_armed_{false};
  size_t sequence_{0};
  Clock::time_point last_feedback_{};
  std::shared_ptr<MotionTelemetry> telemetry_;

  bool receive();
  bool send(const std::array<double, 4> & commands);
  void stop() noexcept;
  void close_port() noexcept;
  void update_states();
  hardware_interface::return_type fail(const std::string & reason);
};

}  // namespace hiorobot
#endif  // HIOROBOT__MOTION2350_SYSTEM_HPP_
