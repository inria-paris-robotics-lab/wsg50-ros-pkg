#ifndef WSG_50_INTERFACE_HPP
#define WSG_50_INTERFACE_HPP
#include "rclcpp/rclcpp.hpp"


#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include <string.h>

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

#include <class_loader/class_loader.hpp>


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

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;



private:
  WSG50Driver wsg_;
  std::string joint_name_;
  double last_goal_position_ = std::numeric_limits<double>::quiet_NaN();
  double last_goal_speed_ = std::numeric_limits<double>::quiet_NaN();
  int mode_;
  // URDF <mimic> joints of the gripper joint (the two fingers, 0.5 * width each): exported as position /
  // velocity state interfaces so joint_states and controllers see them. Filled in on_init, never resized
  // afterwards (the exported interfaces point into it).
  struct MimicState
  {
    std::string name;
    double multiplier;
    double offset;
    double position = 0.0;
    double velocity = 0.0;
  };
  std::vector<MimicState> mimics_;

  // Published width, clamped to the URDF limits of the gripper joint: with custom fingers the measured
  // width goes slightly out of range when closed (e.g. -0.1 mm), which MoveIt rejects as start state.
  double width_state_ = 0.0;
  double width_min_ = -std::numeric_limits<double>::infinity();
  double width_max_ = std::numeric_limits<double>::infinity();

  // Commands are sent from this thread, never from write(): the driver's TCP send waits for the
  // communication mutex that its read thread holds during a blocking recv() (serialized link), which
  // froze the whole ros2_control loop (UR arms included) for 15-50 ms on every gripper command.
  // write() only hands over the latest target width (try_lock, never blocks); a newer target replaces
  // one not sent yet. The link itself is used exactly as before.
  void command_loop();
  void stop_command_thread();
  // Position control on top of the WSG grasping state machine (behaviour measured on the gripper):
  //  - target >= grasp_width_: STOP (aborts a running move, else the new one is rejected with
  //    E_ALREADY_RUNNING) + MOVE with stop_on_block: stops on contact (ERROR / E_AXIS_BLOCKED, no fast stop,
  //    the next MOVE is accepted as is) instead of pushing.
  //  - target < grasp_width_: GRASP (force-controlled hold, HOLDING). Needs "Part Width Tolerance" at its
  //    maximum (web interface) to accept a contact at any width.
  //  - leaving a grasp: RELEASE from HOLDING only (RELEASE from IDLE is E_ACCESS_DENIED -> ERROR).
  //  - FAST STOP: acknowledged before the next command.
  // Returns false if a command could not be sent.
  bool apply_target(double width);
  // "script" control mode: the gripper runs wsg_50_driver/scripts/teleop_spring.lua or teleop_clamp.lua, which tracks a width target with
  // a speed loop on the gripper (~90 Hz) and clamps a touched part with a force growing with the target depth
  // below the contact width (FMIN at contact -> max_force_ force_travel_ deeper). The target is streamed at
  // kScriptRate with a speed feed-forward estimated from the successive targets.
  void script_loop();
  bool send_script_target(double width, double speed);
  bool script_mode_ = false;      // hardware parameter control_mode: "native" (default) or "script"
  double max_force_ = 20.0;       // N, hardware parameter max_force (script mode)
  double force_travel_ = 0.020;   // m, hardware parameter force_travel (script mode)
  static constexpr double kScriptRate = 50.0;      // Hz
  static constexpr double kScriptTimeout = 0.5;    // s without reply -> error logged
  std::thread cmd_thread_;
  std::mutex cmd_mutex_;
  std::condition_variable cmd_cv_;
  bool cmd_running_ = false;     // guarded by cmd_mutex_
  bool cmd_pending_ = false;     // guarded by cmd_mutex_
  double cmd_width_ = std::numeric_limits<double>::quiet_NaN();  // guarded by cmd_mutex_
  std::atomic<bool> cmd_failed_{false};
  double grasp_width_ = 0.010;   // m, hardware parameter "grasp_width"
  bool grasping_ = false;        // command thread only: a GRASP was sent and not released yet
  double last_sent_width_ = std::numeric_limits<double>::quiet_NaN();  // command thread only
  // Commands are spaced by at least this period (latest target wins in between): every new position
  // target is a STOP + MOVE, and a STOP aborts the previous MOVE, so a target updated every cycle would
  // keep the fingers from moving at all.
  static constexpr double kMinCommandPeriod = 0.05;  // s
  static constexpr double kPositionDeadband = 0.001;  // m
  static constexpr double kRetryTolerance = 0.002;  // m, idle this far from the target: MOVE re-sent
};
}

#endif  // WSG_50_INTERFACE_HPP

