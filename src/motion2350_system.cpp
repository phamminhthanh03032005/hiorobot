#include "hiorobot/motion2350_system.hpp"
#include "hiorobot/motion_telemetry.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

#include "nlohmann/json.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace hiorobot
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

Motion2350System::~Motion2350System() {close_port();}

CallbackReturn Motion2350System::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    const auto & info = params.hardware_info;
    if (info.joints.size() != 4) {throw std::runtime_error("Exactly four wheel joints required");}
    for (const auto & name : joints_) {
      const auto joint = std::find_if(info.joints.begin(), info.joints.end(),
        [&name](const auto & item) {return item.name == name;});
      if (joint == info.joints.end() || joint->command_interfaces.size() != 1 ||
        joint->command_interfaces[0].name != "velocity" || joint->state_interfaces.size() != 2)
      {
        throw std::runtime_error("Invalid wheel interfaces: " + name);
      }
      for (const auto & state : {"position", "velocity"}) {
        if (std::none_of(joint->state_interfaces.begin(), joint->state_interfaces.end(),
          [&state](const auto & item) {return item.name == state;}))
        {
          throw std::runtime_error("Missing wheel state: " + name + "/" + state);
        }
      }
    }
    device_ = info.hardware_parameters.at("serial_port");
    const auto positive = [&info](const std::string & key, double fallback) {
        const auto it = info.hardware_parameters.find(key);
        const double value = it == info.hardware_parameters.end() ? fallback : std::stod(it->second);
        if (!std::isfinite(value) || value <= 0) {throw std::runtime_error("Invalid " + key);}
        return value;
      };
    feedback_timeout_ = positive("feedback_timeout", 0.5);
    startup_timeout_ = positive("startup_timeout", 8.0);
    wheel_speed_limit_ = positive("wheel_speed_limit", 3.0);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Motion configuration: %s", ex.what());
    return CallbackReturn::ERROR;
  }
  // Timer tren node cua framework phat cam bien, khong publish trong read()/write().
  if (auto node = get_node()) {
    telemetry_ = MotionTelemetry::create(node, feedback_timeout_);
  }
  // Jazzy tu tao command/state interfaces tu URDF. read()/write() cap nhat chung.
  return CallbackReturn::SUCCESS;
}

CallbackReturn Motion2350System::on_configure(const rclcpp_lifecycle::State &)
{
  close_port();
  fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    RCLCPP_ERROR(get_logger(), "Open %s: %s", device_.c_str(), std::strerror(errno));
    return CallbackReturn::ERROR;
  }
  // Dung rieng cong USB: dong miniterm/test_pi_usb truoc khi launch.
  if (flock(fd_, LOCK_EX | LOCK_NB) != 0 || ioctl(fd_, TIOCEXCL) != 0) {
    RCLCPP_ERROR(get_logger(), "Cannot claim serial port: %s", std::strerror(errno));
    close_port();
    return CallbackReturn::ERROR;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    close_port();
    return CallbackReturn::ERROR;
  }
  cfmakeraw(&tty);
  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    close_port();
    return CallbackReturn::ERROR;
  }
  int dtr = TIOCM_DTR;
  (void)ioctl(fd_, TIOCMBIS, &dtr);
  tcflush(fd_, TCIFLUSH);
  buffer_.clear();
  sequence_ = 0;
  const auto start = Clock::now();
  auto next_stop = start;
  size_t seen = 0;
  int stationary = 0;
  // Chi gui lenh 0 khi khoi dong; cho firmware chay va gui JSON hop le.
  while (std::chrono::duration<double>(Clock::now() - start).count() < startup_timeout_) {
    if (Clock::now() >= next_stop) {
      if (!send({0, 0, 0, 0})) {break;}
      next_stop = Clock::now() + std::chrono::milliseconds(100);
    }
    if (!receive()) {break;}
    if (seen != sequence_) {
      seen = sequence_;
      stationary = std::all_of(velocity_.begin(), velocity_.end(),
        [](double v) {return std::abs(v) < 0.15;}) ? stationary + 1 : 0;
      if (stationary >= 3) {
        origin_ = position_;
        RCLCPP_INFO(get_logger(), "Motion ready on %s; wheel order LF, RF, LB, RB", device_.c_str());
        return CallbackReturn::SUCCESS;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  RCLCPP_ERROR(get_logger(), "No stationary JSON feedback from Motion: %s. Run code.py, not REPL.", error_.c_str());
  close_port();
  return CallbackReturn::ERROR;
}

CallbackReturn Motion2350System::on_activate(const rclcpp_lifecycle::State &)
{
  if (!receive() || sequence_ == 0 || !firmware_armed_ ||
    std::chrono::duration<double>(Clock::now() - last_feedback_).count() > feedback_timeout_)
  {
    stop();
    return CallbackReturn::ERROR;
  }
  // Lay moc goc moi de odometry khong nhay khi encoder da quay truoc khi launch.
  origin_ = position_;
  for (const auto & name : joints_) {set_command(name + "/velocity", 0.0);}
  update_states();
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn Motion2350System::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  stop();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Motion2350System::on_cleanup(const rclcpp_lifecycle::State &)
{close_port(); return CallbackReturn::SUCCESS;}
CallbackReturn Motion2350System::on_shutdown(const rclcpp_lifecycle::State &)
{close_port(); return CallbackReturn::SUCCESS;}
CallbackReturn Motion2350System::on_error(const rclcpp_lifecycle::State &)
{close_port(); return CallbackReturn::SUCCESS;}

bool Motion2350System::receive()
{
  char chunk[2048];
  for (int attempt = 0; attempt < 16; ++attempt) {
    const auto size = ::read(fd_, chunk, sizeof(chunk));
    if (size <= 0) {
      if (size < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        error_ = std::strerror(errno);
        return false;
      }
      break;
    }
    buffer_.append(chunk, static_cast<size_t>(size));
    if (buffer_.size() > 16384) {error_ = "Serial buffer overflow"; return false;}
    size_t end;
    while ((end = buffer_.find('\n')) != std::string::npos) {
      const auto line = buffer_.substr(0, end);
      buffer_.erase(0, end + 1);
      // Cap nhat ca 4 banh cung luc; bo qua dong REPL/log/JSON thieu truong.
      const auto packet = nlohmann::json::parse(line, nullptr, false);
      if (packet.is_discarded() || !packet.is_object()) {continue;}
      if (!packet.contains("safety_version") || packet["safety_version"] != 2 ||
        !packet.contains("hw_watchdog") || !packet["hw_watchdog"].is_boolean() ||
        !packet["hw_watchdog"].get<bool>() || !packet.contains("cmd_armed") ||
        !packet["cmd_armed"].is_boolean())
      {
        error_ = "Motion requires safety firmware v2 with hardware watchdog";
        return false;
      }
      firmware_armed_ = packet["cmd_armed"].get<bool>();
      if (!packet.contains("wheel_speed_limit") ||
        !packet["wheel_speed_limit"].is_number() ||
        !std::isfinite(packet["wheel_speed_limit"].get<double>()) ||
        packet["wheel_speed_limit"].get<double>() < wheel_speed_limit_)
      {
        error_ = "Firmware wheel speed limit is missing or too low; update Motion and Pi together";
        return false;
      }
      if (active_ && !firmware_armed_) {
        error_ = "Motion command guard latched; keep motor power off and inspect the fault";
        return false;
      }
      std::array<double, 4> p{}, v{};
      bool valid = true;
      for (const auto & key : {"p", "v"}) {
        if (!packet.contains(key) || !packet[key].is_array() || packet[key].size() != 4) {
          valid = false; break;
        }
        for (size_t i = 0; i < 4; ++i) {
          if (!packet[key][i].is_number()) {valid = false; break;}
          const double value = packet[key][i].get<double>();
          if (!std::isfinite(value)) {valid = false; break;}
          (key[0] == 'p' ? p : v)[i] = value;
        }
        if (!valid) {break;}
      }
      if (!valid) {continue;}
      position_ = p;
      velocity_ = v;
      last_feedback_ = Clock::now();
      ++sequence_;
      if (telemetry_) {telemetry_->update(packet);}
    }
  }
  return true;
}

void Motion2350System::update_states()
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    set_state(joints_[i] + "/position", position_[i] - origin_[i]);
    set_state(joints_[i] + "/velocity", velocity_[i]);
  }
}

return_type Motion2350System::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (fd_ < 0) {return return_type::ERROR;}
  if (!receive()) {return fail("Serial read: " + error_);}
  if (sequence_ == 0 ||
    std::chrono::duration<double>(Clock::now() - last_feedback_).count() > feedback_timeout_)
  {
    return fail("Motion feedback timed out; controllers must be restarted after reconnecting");
  }
  update_states();
  return return_type::OK;
}

return_type Motion2350System::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::array<double, 4> commands{};
  double largest = 0;
  if (active_) {
    if (std::chrono::duration<double>(Clock::now() - last_feedback_).count() > feedback_timeout_) {
      return fail("No fresh feedback before write");
    }
    for (size_t i = 0; i < joints_.size(); ++i) {
      commands[i] = get_command(joints_[i] + "/velocity");
      if (!std::isfinite(commands[i])) {return fail("Non-finite wheel command");}
      largest = std::max(largest, std::abs(commands[i]));
    }
    // Neu vuot gioi han, giam cung ty le de giu ty le trai/phai cua lenh quay.
    if (largest > wheel_speed_limit_) {
      for (auto & value : commands) {value *= wheel_speed_limit_ / largest;}
    }
  }
  // Firmware da chuan hoa dau encoder/motor; khong dao dau banh phai o day.
  return send(commands) ? return_type::OK : fail("Serial write: " + error_);
}

bool Motion2350System::send(const std::array<double, 4> & commands)
{
  if (fd_ < 0) {error_ = "Port is closed"; return false;}
  std::ostringstream message;
  message.imbue(std::locale::classic());
  message << std::fixed << std::setprecision(3) << "CMD";
  for (double value : commands) {message << ',' << value;}
  message << '\n';
  const auto line = message.str();
  if (::write(fd_, line.data(), line.size()) != static_cast<ssize_t>(line.size())) {
    error_ = "Incomplete or failed command write";
    return false;
  }
  return true;
}

void Motion2350System::stop() noexcept
{
  // Newline dau dong huy mot lenh dang do neu lan write truoc bi ngan.
  constexpr char zero[] = "\nCMD,0.000,0.000,0.000,0.000\n";
  if (fd_ >= 0) {
    for (int i = 0; i < 3; ++i) {(void)::write(fd_, zero, sizeof(zero) - 1);}
  }
}

void Motion2350System::close_port() noexcept
{
  active_ = false;
  firmware_armed_ = false;
  if (telemetry_) {telemetry_->reset();}
  stop();
  if (fd_ >= 0) {::close(fd_); fd_ = -1;}
}

return_type Motion2350System::fail(const std::string & reason)
{
  active_ = false;
  stop();
  RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
  return return_type::ERROR;
}

}  // namespace hiorobot

PLUGINLIB_EXPORT_CLASS(hiorobot::Motion2350System, hardware_interface::SystemInterface)
