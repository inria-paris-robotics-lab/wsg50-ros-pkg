#ifndef WSG_50_INTERFACE_HPP
#define WSG_50_INTERFACE_HPP

#include <atomic>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "wsg_50_interface/wsg_50.hpp"

namespace wsg_50_interface
{

class WSG50HardwareInterface : public hardware_interface::SystemInterface
{
public:
  WSG50HardwareInterface();
  ~WSG50HardwareInterface() override;

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  WSG50Driver wsg_;
  std::string joint_name_;
  double last_goal_position_ = std::numeric_limits<double>::quiet_NaN();
  double last_goal_speed_ = std::numeric_limits<double>::quiet_NaN();
  int mode_;

  // Finger joints (URDF <mimic> of the gripper joint). Never resized after on_init: interfaces point into it.
  struct MimicState
  {
    std::string name;
    double multiplier;
    double offset;
    double position = 0.0;
    double velocity = 0.0;
  };
  std::vector<MimicState> mimics_;

  // Clamped to the URDF limits: custom fingers read slightly out of range when closed, which MoveIt rejects.
  double width_state_ = 0.0;
  double width_min_ = -std::numeric_limits<double>::infinity();
  double width_max_ = std::numeric_limits<double>::infinity();

  // Commands are sent from a thread, not write(): a TCP send waits for the driver's comm mutex and used to
  // block the whole ros2_control loop. write() only hands over the latest target.
  void command_loop();
  void stop_command_thread();
  // Native mode: MOVE (stop on contact) above grasp_width_, GRASP below, RELEASE when leaving a grasp.
  bool apply_target(double width);
  // Script mode: streams the target to teleop_spring.lua / teleop_clamp.lua running on the gripper.
  void script_loop();
  bool send_script_target(double width, double speed);

  bool script_mode_ = true;
  double max_force_ = 20.0;       // N
  double force_travel_ = 0.020;   // m
  static constexpr double kScriptRate = 50.0;     // Hz
  static constexpr double kScriptTimeout = 0.5;   // s

  std::thread cmd_thread_;
  std::mutex cmd_mutex_;
  std::condition_variable cmd_cv_;
  bool cmd_running_ = false;  // guarded by cmd_mutex_
  bool cmd_pending_ = false;  // guarded by cmd_mutex_
  double cmd_width_ = std::numeric_limits<double>::quiet_NaN();  // guarded by cmd_mutex_
  std::atomic<bool> cmd_failed_{false};
  double grasp_width_ = 0.010;  // m
  bool grasping_ = false;
  double last_sent_width_ = std::numeric_limits<double>::quiet_NaN();

  // Each target is a STOP + MOVE, so targets sent every cycle would keep the fingers from moving.
  static constexpr double kMinCommandPeriod = 0.05;   // s
  static constexpr double kPositionDeadband = 0.001;  // m
  static constexpr double kRetryTolerance = 0.002;    // m
};

}  // namespace wsg_50_interface

#endif  // WSG_50_INTERFACE_HPP
