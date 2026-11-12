#include "hiorobot/motion_telemetry.hpp"

#include <cmath>
#include "nlohmann/json.hpp"

namespace hiorobot
{
namespace
{
bool number(const nlohmann::json & packet, const char * key, double & value)
{
  if (!packet.contains(key) || !packet[key].is_number()) {return false;}
  value = packet[key].get<double>();
  return std::isfinite(value);
}

bool vector3(const nlohmann::json & packet, const char * key, std::array<double, 3> & value)
{
  if (!packet.contains(key) || !packet[key].is_array() || packet[key].size() != 3) {
    return false;
  }
  for (size_t i = 0; i < 3; ++i) {
    if (!packet[key][i].is_number()) {return false;}
    value[i] = packet[key][i].get<double>();
    if (!std::isfinite(value[i])) {return false;}
  }
  return true;
}

bool flag(const nlohmann::json & packet, const char * key)
{
  return packet.contains(key) && packet[key].is_boolean() && packet[key].get<bool>();
}
}  // namespace

MotionTelemetry::MotionTelemetry(const rclcpp::Node::SharedPtr & node, double max_age)
: node_(node), max_age_(max_age)
{
  imu_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS());
  raw_imu_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(
    "/imu/data_raw", rclcpp::SensorDataQoS());
  range_pub_ = node_->create_publisher<sensor_msgs::msg::Range>(
    "/ultrasonic/range", rclcpp::SensorDataQoS());
}

std::shared_ptr<MotionTelemetry> MotionTelemetry::create(
  const rclcpp::Node::SharedPtr & node, double max_age)
{
  auto result = std::shared_ptr<MotionTelemetry>(new MotionTelemetry(node, max_age));
  // Weak pointer tranh vong tham chieu va callback truy cap driver da huy.
  std::weak_ptr<MotionTelemetry> weak = result;
  result->timer_ = node->create_wall_timer(std::chrono::milliseconds(20), [weak]() {
      if (auto self = weak.lock()) {self->publish();}
    });
  return result;
}

void MotionTelemetry::update(const nlohmann::json & packet)
{
  Sample sample;
  sample.sequence = ++next_sequence_;
  sample.received = Clock::now();
  sample.stamp_ns = node_->now().nanoseconds();
  const bool version_ok = packet.contains("sensor_version") &&
    packet["sensor_version"].is_number_integer() && packet["sensor_version"] == 1;
  if (!version_ok) {
    RCLCPP_WARN_ONCE(node_->get_logger(),
      "Motion firmware has no sensor validity metadata; wheels still work. "
      "Update code.py before using IMU/range topics.");
  } else {
    sample.imu_valid = flag(packet, "imu_ok") &&
      vector3(packet, "gyro", sample.gyro) && vector3(packet, "accel", sample.acceleration) &&
      number(packet, "gz", sample.yaw_rate);
    double distance_cm{};
    sample.range_valid = flag(packet, "d_ok") && number(packet, "d", distance_cm) &&
      number(packet, "d_age", sample.range_age) && sample.range_age >= 0 &&
      sample.range_age <= 0.3 && distance_cm >= 2.0 && distance_cm <= 250.0 &&
      packet.contains("d_seq") && packet["d_seq"].is_number_unsigned();
    if (sample.range_valid) {
      sample.range = distance_cm / 100.0;  // Firmware cm -> ROS m.
      sample.range_sequence = packet["d_seq"].get<uint64_t>();
    }
  }
  // Bo mot mau cam bien neu timer dang doc; khong bat read() cua motor cho mutex.
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (lock.owns_lock()) {sample_ = sample;}
}

void MotionTelemetry::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  sample_ = Sample{};
}

void MotionTelemetry::publish()
{
  Sample sample;
  {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {return;}
    sample = sample_;
  }
  if (sample.sequence == 0 || sample.sequence == published_sequence_ ||
    std::chrono::duration<double>(Clock::now() - sample.received).count() > max_age_)
  {
    return;
  }
  published_sequence_ = sample.sequence;
  const builtin_interfaces::msg::Time stamp = rclcpp::Time(sample.stamp_ns);
  if (sample.imu_valid) {
    sensor_msgs::msg::Imu raw;
    raw.header.stamp = stamp;
    raw.header.frame_id = "imu_sensor_frame";
    raw.orientation.w = 1.0;
    raw.orientation_covariance[0] = -1.0;  // Chua uoc luong orientation.
    raw.angular_velocity.x = sample.gyro[0];
    raw.angular_velocity.y = sample.gyro[1];
    raw.angular_velocity.z = sample.gyro[2];
    raw.linear_acceleration.x = sample.acceleration[0];
    raw.linear_acceleration.y = sample.acceleration[1];
    raw.linear_acceleration.z = sample.acceleration[2];
    // Covariance 0 = chua biet; can do nhieu truoc khi dung EKF.
    raw_imu_pub_->publish(raw);

    sensor_msgs::msg::Imu yaw;
    yaw.header.stamp = stamp;
    yaw.header.frame_id = "base_link";
    yaw.orientation.w = 1.0;
    yaw.orientation_covariance[0] = -1.0;
    yaw.linear_acceleration_covariance[0] = -1.0;
    yaw.angular_velocity.z = sample.yaw_rate;
    // gz la truc yaw da chon trong firmware. Can test quay trai duong/phai am.
    imu_pub_->publish(yaw);
  }
  if (sample.range_valid &&
    (!range_seen_ || sample.range_sequence != published_range_sequence_))
  {
    sensor_msgs::msg::Range range;
    range.header.stamp = rclcpp::Time(
      sample.stamp_ns - static_cast<int64_t>(sample.range_age * 1e9));
    range.header.frame_id = "ultrasonic_frame";
    range.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    range.field_of_view = 0.261799F;  // Gia dinh danh dinh 15 do, chua do lai.
    range.min_range = 0.02F;
    range.max_range = 2.5F;  // Gioi han bao thu theo timeout 15 ms cua firmware.
    range.range = static_cast<float>(sample.range);
    range_pub_->publish(range);
    range_seen_ = true;
    published_range_sequence_ = sample.range_sequence;
  }
}
}  // namespace hiorobot
