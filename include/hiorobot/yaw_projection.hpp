#ifndef HIOROBOT__YAW_PROJECTION_HPP_
#define HIOROBOT__YAW_PROJECTION_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace hiorobot
{
// Planar robot: learn the sensor's vertical direction while stopped on level ground.
// This avoids treating a tilted board's raw Z as the exact body yaw axis.
class YawProjection
{
public:
  using Vector = std::array<double, 3>;
  explicit YawProjection(size_t samples = 150, double variance_floor = 0.0004)
  : samples_(samples), variance_floor_(variance_floor)
  {
    if (samples < 30 || samples > 10000 || !std::isfinite(variance_floor) || variance_floor <= 0) {
      throw std::invalid_argument("Invalid IMU calibration settings");
    }
  }

  static double dot(const Vector & a, const Vector & b)
  {return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];}

  bool calibrate(const Vector & gyro, const Vector & acceleration, bool stationary)
  {
    if (ready_) {return true;}
    const double gravity = std::sqrt(dot(acceleration, acceleration));
    if (!stationary || !std::isfinite(gravity) || gravity < 7.5 || gravity > 12.0 ||
      !std::isfinite(dot(gyro, gyro)) || dot(gyro, gyro) > 0.05 * 0.05)
    {
      reset();
      return false;
    }
    gyros_.push_back(gyro);
    for (size_t i = 0; i < 3; ++i) {sum_acc_[i] += acceleration[i];}
    if (gyros_.size() < samples_) {return false;}
    const double norm = std::sqrt(dot(sum_acc_, sum_acc_));
    if (norm <= 0) {reset(); return false;}
    for (size_t i = 0; i < 3; ++i) {up_[i] = sum_acc_[i] / norm;}
    for (const auto & g : gyros_) {
      for (size_t i = 0; i < 3; ++i) {bias_[i] += g[i] / samples_;}
    }
    double variance = 0;
    for (const auto & g : gyros_) {
      Vector centered{};
      for (size_t i = 0; i < 3; ++i) {centered[i] = g[i] - bias_[i];}
      const double z = dot(centered, up_);
      variance += z * z / (samples_ - 1);
    }
    variance_ = std::max(variance, variance_floor_);
    ready_ = true;
    gyros_.clear();
    return true;
  }

  double yaw_rate(const Vector & gyro) const
  {
    if (!ready_) {throw std::logic_error("IMU not calibrated");}
    Vector centered{};
    for (size_t i = 0; i < 3; ++i) {centered[i] = gyro[i] - bias_[i];}
    return dot(centered, up_);
  }
  bool ready() const {return ready_;}
  double variance() const {return variance_;}
  const Vector & up() const {return up_;}
  void reset()
  {gyros_.clear(); sum_acc_ = {}; bias_ = {}; ready_ = false; variance_ = variance_floor_;}

private:
  size_t samples_;
  double variance_floor_, variance_{0.0004};
  bool ready_{false};
  Vector up_{0, 0, 1}, sum_acc_{}, bias_{};
  std::vector<Vector> gyros_;
};
}  // namespace hiorobot
#endif
