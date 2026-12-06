#include "ugv_hoverboard_hardware/hoverboard_system.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ugv_hoverboard_hardware
{

namespace
{

using hardware_interface::CallbackReturn;

constexpr double kRadPerSecPerRpm = 2.0 * M_PI / 60.0;

double now_s()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

rclcpp::Logger logger() {return rclcpp::get_logger("HoverboardSystem");}

class Params
{
public:
  explicit Params(const std::unordered_map<std::string, std::string> & p) : p_(p) {}

  std::string str(const std::string & name, const std::string & fallback) const
  {
    auto it = p_.find(name);
    return it == p_.end() || it->second.empty() ? fallback : it->second;
  }
  double num(const std::string & name, double fallback) const
  {
    auto it = p_.find(name);
    if (it == p_.end() || it->second.empty()) {return fallback;}
    try {
      return std::stod(it->second);
    } catch (const std::exception &) {
      throw std::runtime_error("parameter " + name + " is not a number: " + it->second);
    }
  }
  int integer(const std::string & name, int fallback) const
  {
    return static_cast<int>(std::lround(num(name, fallback)));
  }
  bool flag(const std::string & name, bool fallback) const
  {
    auto it = p_.find(name);
    if (it == p_.end() || it->second.empty()) {return fallback;}
    const std::string & v = it->second;
    if (v == "true" || v == "True" || v == "1") {return true;}
    if (v == "false" || v == "False" || v == "0") {return false;}
    throw std::runtime_error("parameter " + name + " must be true or false: " + v);
  }

private:
  const std::unordered_map<std::string, std::string> & p_;
};

}  // namespace

HoverboardSystem::~HoverboardSystem()
{
  stop_io();
}

CallbackReturn HoverboardSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    // Names follow hardware.yaml's ugv_base_node.hoverboard.* keys (dots -> underscores).
    const Params p(info_.hardware_parameters);
    port_name_ = p.str("port", "/dev/ttyS3");
    baudrate_ = p.integer("baudrate", 115200);
    LinkSettings & s = settings_;
    s.speed_loop = p.flag("speed_loop", true);
    s.ticks_per_rev = p.integer("ticks_per_rev", 90);
    s.encoder_wrap = p.integer("encoder_wrap", 9000);
    s.swap_wheels = p.flag("swap_wheels", false);
    s.invert_left = p.flag("invert_left", false);
    s.invert_right = p.flag("invert_right", false);
    s.mb_invert_left = p.flag("mainboard_invert_left", false);
    s.mb_invert_right = p.flag("mainboard_invert_right", false);
    s.counter_invert_left = p.flag("mainboard_counter_invert_left", false);
    s.counter_invert_right = p.flag("mainboard_counter_invert_right", false);
    s.speed_coeff = p.num("mainboard_speed_coeff", 1.0);
    s.steer_coeff = p.num("mainboard_steer_coeff", 0.5);
    s.n_mot_max = p.num("mainboard_n_mot_max", 1000.0);
    s.cmd_period = p.num("cmd_period", 0.05);
    s.cmd_timeout = p.num("cmd_timeout", 1.0);
    s.min_rpm = p.num("min_rpm", 0.0);
    s.slow_rpm = p.num("slow_rpm", 10.0);
    s.gains.static_push = p.num("loop_static", 60.0);
    s.gains.kff = p.num("loop_kff", 1.0);
    s.gains.kp = p.num("loop_kp", 2.0);
    s.gains.ki = p.num("loop_ki", 8.0);
    s.gains.i_max = p.num("loop_i_max", 300.0);
    s.gains.u_max = p.num("loop_u_max", 500.0);
    s.battery.protect = p.flag("battery_protect", true);
    s.battery.cells = p.integer("battery_cells", 10);
    s.battery.low = p.num("battery_low", 3.55);
    s.battery.critical = p.num("battery_critical", 3.45);
    s.battery.recover = p.num("battery_recover", 3.70);
    s.battery.low_speed_scale = p.num("battery_low_speed_scale", 0.5);
    joints_ = {p.str("left_wheel_joint", "left_wheel_joint"),
      p.str("right_wheel_joint", "right_wheel_joint")};
    if (s.ticks_per_rev <= 0 || s.encoder_wrap <= 0 || s.speed_coeff == 0.0 ||
      s.steer_coeff == 0.0 || s.n_mot_max <= 0.0 || s.cmd_period <= 0.0)
    {
      throw std::runtime_error("ticks_per_rev, encoder_wrap, n_mot_max, cmd_period must be > 0 "
              "and the mainboard coefficients non-zero");
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 2) {
    RCLCPP_FATAL(logger(), "expected 2 wheel joints, got %zu", info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (const auto & name : joints_) {
    bool found = false;
    for (const auto & joint : info_.joints) {
      if (joint.name != name) {continue;}
      found = true;
      if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
      {
        RCLCPP_FATAL(logger(), "%s: needs exactly one velocity command interface", name.c_str());
        return CallbackReturn::ERROR;
      }
      bool pos = false, vel = false;
      for (const auto & si : joint.state_interfaces) {
        pos |= si.name == hardware_interface::HW_IF_POSITION;
        vel |= si.name == hardware_interface::HW_IF_VELOCITY;
      }
      if (!pos || !vel) {
        RCLCPP_FATAL(logger(), "%s: needs position and velocity state interfaces", name.c_str());
        return CallbackReturn::ERROR;
      }
    }
    if (!found) {
      RCLCPP_FATAL(logger(), "joint %s not in <ros2_control> (set left_wheel_joint / "
        "right_wheel_joint)", name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> HoverboardSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (int w = 0; w < 2; ++w) {
    out.emplace_back(joints_[w], hardware_interface::HW_IF_POSITION, &position_[w]);
    out.emplace_back(joints_[w], hardware_interface::HW_IF_VELOCITY, &velocity_[w]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> HoverboardSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (int w = 0; w < 2; ++w) {
    out.emplace_back(joints_[w], hardware_interface::HW_IF_VELOCITY, &command_[w]);
  }
  return out;
}

CallbackReturn HoverboardSystem::on_configure(const rclcpp_lifecycle::State &)
{
  stop_io();
  try {
    serial_.open(port_name_, baudrate_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  link_ = std::make_unique<Link>(serial_, settings_);
  if (!node_) {
    node_ = std::make_shared<rclcpp::Node>("hoverboard_hardware");
    battery_pub_ = node_->create_publisher<sensor_msgs::msg::BatteryState>("battery_state", 10);
    diag_pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
  }
  position_ = {0.0, 0.0};
  velocity_ = {0.0, 0.0};
  command_ = {0.0, 0.0};
  revs_offset_ = {0.0, 0.0};
  running_ = true;
  // From here on the board gets a frame every cmd_period, zeros included, so it arms.
  io_thread_ = std::thread(&HoverboardSystem::io_loop, this);
  RCLCPP_INFO(logger(), "%s at %d baud, speed_loop=%s", port_name_.c_str(), baudrate_,
    settings_.speed_loop ? "true (VLT_MODE)" : "false (SPD_MODE)");
  return CallbackReturn::SUCCESS;
}

CallbackReturn HoverboardSystem::on_activate(const rclcpp_lifecycle::State &)
{
  command_ = {0.0, 0.0};
  // Wait briefly for the board, so a missing link is visible at start-up.
  const double deadline = now_s() + 2.0;
  while (now_s() < deadline && !link_->state(now_s()).connected) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  const LinkState st = link_->state(now_s());
  if (!st.connected) {
    RCLCPP_WARN(logger(), "no valid feedback from the mainboard on %s yet (power, GND, TX/RX, "
      "VARIANT_USART at %d baud?); wheels stay stopped until it arrives",
      port_name_.c_str(), baudrate_);
  }
  // Start the joint positions at zero on activation.
  revs_offset_ = st.revs;
  return CallbackReturn::SUCCESS;
}

CallbackReturn HoverboardSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  command_ = {0.0, 0.0};
  if (link_) {
    link_->set_wheel_rpm(0.0, 0.0, now_s());
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn HoverboardSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_io();
  return CallbackReturn::SUCCESS;
}

CallbackReturn HoverboardSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  stop_io();
  return CallbackReturn::SUCCESS;
}

void HoverboardSystem::stop_io()
{
  if (running_.exchange(false) && io_thread_.joinable()) {
    io_thread_.join();
  }
  if (link_ && serial_.is_open()) {
    link_->send_zeros();
  }
  serial_.close();
}

void HoverboardSystem::io_loop()
{
  double next_status = 0.0;
  while (running_) {
    serial_.wait_readable(2);
    const double now = now_s();
    link_->process(now);
    for (const auto & text : link_->take_events()) {
      RCLCPP_WARN(logger(), "%s", text.c_str());
    }
    if (now >= next_status) {
      next_status = now + 0.5;
      publish_status(link_->state(now));
    }
  }
}

void HoverboardSystem::publish_status(const LinkState & st)
{
  const auto stamp = node_->now();
  if (st.connected) {
    sensor_msgs::msg::BatteryState bat;
    bat.header.stamp = stamp;
    bat.voltage = static_cast<float>(st.battery_filtered > 0.0 ? st.battery_filtered : st.battery_v);
    bat.temperature = static_cast<float>(st.temp_c);      // mainboard temperature
    const float nan = std::numeric_limits<float>::quiet_NaN();
    bat.current = bat.charge = bat.capacity = bat.design_capacity = bat.percentage = nan;
    bat.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
    bat.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
    switch (st.battery_state) {
      case Battery::kOk:
      case Battery::kLow:
        bat.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
        break;
      case Battery::kCritical:
        bat.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_DEAD;
        break;
      default:
        bat.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
    }
    bat.present = true;
    bat.location = std::string("hoverboard:") + to_string(st.battery_state);
    battery_pub_->publish(bat);
  }

  diagnostic_msgs::msg::DiagnosticArray diag;
  diag.header.stamp = stamp;
  diagnostic_msgs::msg::DiagnosticStatus s;
  s.name = "hoverboard: mainboard";
  s.hardware_id = port_name_;
  const bool fault = st.faults[0] != Fault::kNone || st.faults[1] != Fault::kNone;
  if (!st.connected) {
    s.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    s.message = "no feedback";
  } else if (fault || st.battery_state == Battery::kCritical) {
    s.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    s.message = fault ? "wheel cut by the speed loop" : "battery critical, wheels stopped";
  } else if (st.battery_state == Battery::kLow || !st.counters) {
    s.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    s.message = st.battery_state == Battery::kLow ? "battery low, speed limited" :
      "no wheel counters (odometry integrates rpm)";
  } else {
    s.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    s.message = "ok";
  }
  auto kv = [&s](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = k;
      item.value = v;
      s.values.push_back(item);
    };
  kv("feedback_bytes", std::to_string(st.layout));
  kv("frames", std::to_string(st.frames));
  kv("checksum_errors", std::to_string(st.checksum_errors));
  kv("battery_v", std::to_string(st.battery_v));
  kv("battery_state", to_string(st.battery_state));
  kv("board_temp_c", std::to_string(st.temp_c));
  kv("rpm_left", std::to_string(st.speed[0]));
  kv("rpm_right", std::to_string(st.speed[1]));
  kv("target_rpm_left", std::to_string(st.target_rpm[0]));
  kv("target_rpm_right", std::to_string(st.target_rpm[1]));
  kv("output_left", std::to_string(st.output[0]));
  kv("output_right", std::to_string(st.output[1]));
  kv("fault_left", std::to_string(static_cast<int>(st.faults[0])));
  kv("fault_right", std::to_string(static_cast<int>(st.faults[1])));
  diag.status.push_back(s);
  diag_pub_->publish(diag);
}

hardware_interface::return_type HoverboardSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!link_) {
    return hardware_interface::return_type::ERROR;
  }
  const LinkState st = link_->state(now_s());
  for (int w = 0; w < 2; ++w) {
    position_[w] = (st.revs[w] - revs_offset_[w]) * 2.0 * M_PI;
    velocity_[w] = st.speed[w] * kRadPerSecPerRpm;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type HoverboardSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!link_) {
    return hardware_interface::return_type::ERROR;
  }
  std::array<double, 2> rpm{};
  for (int w = 0; w < 2; ++w) {
    rpm[w] = std::isfinite(command_[w]) ? command_[w] / kRadPerSecPerRpm : 0.0;
  }
  link_->set_wheel_rpm(rpm[0], rpm[1], now_s());
  return hardware_interface::return_type::OK;
}

}  // namespace ugv_hoverboard_hardware

PLUGINLIB_EXPORT_CLASS(
  ugv_hoverboard_hardware::HoverboardSystem, hardware_interface::SystemInterface)
