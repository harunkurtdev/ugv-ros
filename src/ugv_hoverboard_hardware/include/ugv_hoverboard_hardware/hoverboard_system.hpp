// ros2_control hardware for a hoverboard mainboard (hoverboard-firmware-hack-FOC,
// VARIANT_USART) on a UART: two wheel joints, velocity command [rad/s],
// position [rad] and velocity [rad/s] state. Pairs with diff_drive_controller.
//
// The protocol runs in its own thread, on every feedback frame (~100 Hz),
// independent of the controller_manager update rate: the speed loop (VLT_MODE
// boards), counter unwrapping and the battery guard live in Link (link.hpp).
// read()/write() only exchange the latest state and wheel targets.
//
// <ros2_control name="hoverboard" type="system">
//   <hardware>
//     <plugin>ugv_hoverboard_hardware/HoverboardSystem</plugin>
//     <param name="port">/dev/ttyS3</param>        ... see on_init for every param
//   </hardware>
//   <joint name="left_wheel_joint">  velocity command; position + velocity state
//   <joint name="right_wheel_joint"> ...
// </ros2_control>
//
// Also publishes /battery_state (sensor_msgs/BatteryState) and /diagnostics
// at 2 Hz, from the protocol thread.

#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "ugv_hoverboard_hardware/link.hpp"
#include "ugv_hoverboard_hardware/serial_port.hpp"

namespace ugv_hoverboard_hardware
{

class HoverboardSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(HoverboardSystem)
  ~HoverboardSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void stop_io();
  void io_loop();
  void publish_status(const LinkState & st);

  std::string port_name_;
  int baudrate_ = 115200;
  LinkSettings settings_;
  std::array<std::string, 2> joints_;           // left, right

  SerialPort serial_;
  std::unique_ptr<Link> link_;
  std::thread io_thread_;
  std::atomic<bool> running_{false};

  std::array<double, 2> position_{};            // rad
  std::array<double, 2> velocity_{};            // rad/s
  std::array<double, 2> command_{};             // rad/s
  std::array<double, 2> revs_offset_{};

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
};

}  // namespace ugv_hoverboard_hardware
