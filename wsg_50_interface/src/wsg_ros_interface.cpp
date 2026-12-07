#include <cstring>
#include <chrono>
#include <algorithm>
#include <wsg_50_interface/wsg_ros_interface.hpp>
namespace wsg_50_interface
{

  WSG50HardwareInterface::WSG50HardwareInterface(): wsg_(), last_goal_position_(0.0),mode_(0){}

  WSG50HardwareInterface::~WSG50HardwareInterface(){ stop_command_thread(); }

  hardware_interface::CallbackReturn WSG50HardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
  {
    // Check if the hardware interface is valid
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Getting the gripper parameters
    wsg_.name_ = info.joints[0].name; 
    const auto limits = info.limits.find(wsg_.name_);
    if (limits != info.limits.end() && limits->second.has_position_limits)
    {
      width_min_ = limits->second.min_position;
      width_max_ = limits->second.max_position;
    }
    wsg_.ip_ = info.hardware_parameters.at("ip_address");
    wsg_.port_ = std::stoi(info.hardware_parameters.at("port"));
    wsg_.protocol_ = info.hardware_parameters.at("protocol");
    wsg_.rate_ = std::stod(info.hardware_parameters.at("rate"));
    wsg_.grasping_force_ = std::stod(info.hardware_parameters.at("grasping_force"));
    wsg_.goal_speed_ = std::stod(info.hardware_parameters.at("speed"));
    wsg_.finger_sensors_ = (info.hardware_parameters.at("finger_sensors") == "true");
    auto param = [&info](const char * name) -> const std::string * {
      const auto it = info.hardware_parameters.find(name);
      return it == info.hardware_parameters.end() ? nullptr : &it->second;
    };
    if (const auto * mode = param("control_mode"))
    {
      if (*mode != "native" && *mode != "script")
      {
        RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "control_mode must be 'native' or 'script', got '%s'", mode->c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      script_mode_ = (*mode == "script");
    }
    if (const auto * v = param("max_force")) max_force_ = std::stod(*v);
    if (const auto * v = param("force_travel")) force_travel_ = std::stod(*v);
    RCLCPP_INFO(rclcpp::get_logger("WSG50HardwareInterface"), "Control mode: %s%s", script_mode_ ? "script (teleop_*.lua)" : "native",
                script_mode_ ? (", max force " + std::to_string(max_force_) + " N, force travel " + std::to_string(force_travel_ * 1000.0) + " mm").c_str() : "");
    const auto grasp_width = info.hardware_parameters.find("grasp_width");
    if (grasp_width != info.hardware_parameters.end())
    {
      grasp_width_ = std::stod(grasp_width->second);
    }

    // Mimic joints (fingers) declared in the <ros2_control> tag: their URDF <mimic> is parsed into info.mimic_joints.
    for (const auto & mimic : info.mimic_joints)
    {
      if (mimic.mimicked_joint_index != 0)
      {
        RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "Mimic joint '%s' must mimic the gripper joint '%s'",
                     info.joints[mimic.joint_index].name.c_str(), info.joints[0].name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      mimics_.push_back({info.joints[mimic.joint_index].name, mimic.multiplier, mimic.offset});
    }

    // Check the communication protocol
    if (wsg_.protocol_ == "udp")
    {
      wsg_.local_port_ = std::stoi(info.hardware_parameters.at("local_port"));
      RCLCPP_INFO(rclcpp::get_logger("WSG50HardwareInterface"), "\nGripper joint name: %s  \nGripper IP: %s  \nGripper port: %d \nGripper local port: %d \nGripper Protocol: UDP \nGripper rate: %f  \nGripper grasping force: %f\nFingers sensor: %s", wsg_.name_.c_str(), wsg_.ip_.c_str(), wsg_.port_, wsg_.local_port_, wsg_.rate_, wsg_.grasping_force_, wsg_.finger_sensors_ ? "Enabled" : "Disabled");
    }
    else
    {
      if(wsg_.protocol_ != "tcp")
      {
        RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "Invalid protocol specified. Use 'tcp' or 'udp'.");
        return hardware_interface::CallbackReturn::ERROR;
      }
      RCLCPP_INFO(rclcpp::get_logger("WSG50HardwareInterface"), "\nGripper joint name: %s  \nGripper IP: %s  \nGripper port: %d \nGripper Protocol: TCP \nGripper rate: %f  \nGripper grasping force: %f\nFingers sensor: %s", wsg_.name_.c_str(), wsg_.ip_.c_str(), wsg_.port_, wsg_.rate_, wsg_.grasping_force_, wsg_.finger_sensors_ ? "Enabled" : "Disabled");
    }
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn WSG50HardwareInterface::on_activate(const rclcpp_lifecycle::State &)
  {
    RCLCPP_INFO(rclcpp::get_logger("WSG50HardwareInterface"), "Activating WSG50");

    if (script_mode_)
    {
      // State comes with every script reply (50 Hz); the width auto-update only keeps traffic flowing so a
      // send never waits long for the socket mutex held by the reader's recv().
      wsg_.auto_update_ids_ = {0x43};
      wsg_.auto_update_ms_ = 20;
    }
    wsg_.width_received_ = false;
    try {
      if (!wsg_.connect()) {
        RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "Failed to connect to WSG-50");
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (!wsg_.setup()) {
        RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "Failed to setup WSG-50");
        return hardware_interface::CallbackReturn::ERROR;
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "Exception in on_activate: %s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (script_mode_)
    {
      // The script must be running on the gripper: ask for its state and wait for the reply.
      wsg_.script_reply_ns_ = 0;
      wsg_.script_status_ = -1;
      msg_t req; req.id = 0xB0; req.len = 0; req.data = nullptr;
      msg_send(&req);
      for (int i = 0; i < 100 && wsg_.script_reply_ns_ == 0 && wsg_.script_status_ < 0; ++i)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (wsg_.script_reply_ns_ == 0)
      {
        RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"),
                     "control_mode 'script' but the gripper script does not answer (%s): run teleop_spring.lua or teleop_clamp.lua on it "
                     "(Scripting > Interactive Scripting, or as autostart script)",
                     wsg_.script_status_ >= 0 ? status_to_str(static_cast<status_t>(wsg_.script_status_.load())) : "no reply");
        wsg_.disconnect();
        return hardware_interface::CallbackReturn::ERROR;
      }
      RCLCPP_INFO(rclcpp::get_logger("WSG50HardwareInterface"), "Gripper script answers");
    }

    // Controllers hold the width they read when they activate: publish the measured width before returning,
    // never the 0 of a width not received yet (a gripper controller would then close the gripper).
    for (int i = 0; i < 100 && !wsg_.width_received_; ++i)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!wsg_.width_received_)
    {
      RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "No opening width received from the gripper");
      wsg_.disconnect();
      return hardware_interface::CallbackReturn::ERROR;
    }
    width_state_ = std::clamp(wsg_.width_, width_min_, width_max_);
    for (auto & mimic : mimics_)
    {
      mimic.position = mimic.multiplier * width_state_ + mimic.offset;
    }

    // No command until a controller writes one: goal_width_ was never initialized, so the first write()
    // sent a garbage width (e.g. 7e132) to the gripper at startup.
    wsg_.goal_width_ = std::numeric_limits<double>::quiet_NaN();
    last_goal_position_ = std::numeric_limits<double>::quiet_NaN();

    stop_command_thread();
    cmd_failed_ = false;
    cmd_pending_ = false;
    grasping_ = false;
    last_sent_width_ = std::numeric_limits<double>::quiet_NaN();
    cmd_running_ = true;
    cmd_thread_ = script_mode_ ? std::thread(&WSG50HardwareInterface::script_loop, this)
                               : std::thread(&WSG50HardwareInterface::command_loop, this);

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  void WSG50HardwareInterface::command_loop()
  {
    std::unique_lock<std::mutex> lock(cmd_mutex_);
    while (true)
    {
      const bool woken = cmd_cv_.wait_for(lock, std::chrono::milliseconds(100), [this] { return cmd_pending_ || !cmd_running_; });
      if (!cmd_running_)
      {
        return;
      }
      if (!woken)
      {
        // Commands are sent without reading the reply: a MOVE can be rejected (E_ALREADY_RUNNING while the
        // fingers are still stopping) and leave the gripper idle off target. Re-send it in that case only;
        // a MOVE stopped by an object ends in ERROR, not IDLE, so it is not pushed again.
        const bool idle = wsg_.grasp_state_ == GRASP_STATE_IDLE && !(wsg_.system_flags_ & WSG_SF_MOVING);
        if (!grasping_ && idle && std::isfinite(cmd_width_) && std::abs(wsg_.width_ - cmd_width_) > kRetryTolerance)
        {
          RCLCPP_DEBUG(rclcpp::get_logger("WSG50HardwareInterface"), "Gripper idle off target: re-sending");
          last_sent_width_ = std::numeric_limits<double>::quiet_NaN();
          cmd_pending_ = true;
        }
        else
        {
          continue;
        }
      }
      if (wsg_.grasp_state_ < 0)
      {
        // Gripper state / width not received yet (first auto-update): wait, then take the latest target.
        lock.unlock();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        lock.lock();
        continue;
      }
      const double width = cmd_width_;
      cmd_pending_ = false;
      lock.unlock();  // write() can queue the next target while this one is being sent

      const auto start = std::chrono::steady_clock::now();
      if (!apply_target(width))
      {
        RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "Failed to send a command to the gripper");
        cmd_failed_ = true;
      }
      std::this_thread::sleep_until(start + std::chrono::duration<double>(kMinCommandPeriod));

      lock.lock();
    }
  }

  bool WSG50HardwareInterface::apply_target(double width)
  {
    const auto logger = rclcpp::get_logger("WSG50HardwareInterface");
    const int state = wsg_.grasp_state_;
    const float target_mm = static_cast<float>(width * 1000.0);
    const float current_mm = static_cast<float>(wsg_.width_ * 1000.0);
    const float speed = static_cast<float>(wsg_.goal_speed_);

    if (wsg_.system_flags_ & WSG_SF_FAST_STOP)
    {
      RCLCPP_WARN(logger, "Gripper in FAST STOP: acknowledging");
      if (ack_fault(true) != 0) return false;
    }

    if (width < grasp_width_)
    {
      if (grasping_)
      {
        return true;  // already grasping / holding
      }
      if (state == GRASP_STATE_ERROR && ack_fault(true) != 0) return false;
      if (state == GRASP_STATE_POSITIONING || state == GRASP_STATE_RELEASING)
      {
        if (stop(true) != 0) return false;
      }
      // Never above the current width: GRASP moves toward its width, so a larger one opens (inner grip).
      const float nominal = std::max(0.0f, std::min(target_mm, current_mm));
      RCLCPP_INFO(logger, "Gripper: GRASP %.1f mm", nominal);
      grasping_ = true;
      last_sent_width_ = std::numeric_limits<double>::quiet_NaN();
      return grasp(nominal, speed, true) == 0;
    }

    if (grasping_)
    {
      grasping_ = false;
      if (state == GRASP_STATE_HOLDING)
      {
        // RELEASE opens only (it does not pinch); a target inside the part is reached by the next MOVEs.
        const float open_mm = std::max(target_mm, current_mm + 5.0f);
        RCLCPP_INFO(logger, "Gripper: RELEASE to %.1f mm", open_mm);
        last_sent_width_ = open_mm / 1000.0;
        return release(open_mm, speed, true) == 0;
      }
      if (state == GRASP_STATE_ERROR && ack_fault(true) != 0) return false;
    }

    // Position mode. STOP aborts a running MOVE (a MOVE while moving is rejected); not accepted in ERROR,
    // where the MOVE is accepted as is.
    if (std::abs(width - last_sent_width_) < kPositionDeadband && state != GRASP_STATE_ERROR)
    {
      return true;  // same target as the MOVE already sent
    }
    if (state != GRASP_STATE_ERROR && stop(true) != 0) return false;
    RCLCPP_DEBUG(logger, "Gripper: MOVE %.1f mm", target_mm);
    last_sent_width_ = width;
    return move(target_mm, speed, true, true) == 0;
  }

  bool WSG50HardwareInterface::send_script_target(double width, double speed)
  {
    // 0xB1 TARGET: width [mm], max speed [mm/s], max force [N], force travel [mm], target speed [mm/s]
    const float payload_f[5] = {static_cast<float>(width * 1000.0), static_cast<float>(wsg_.goal_speed_),
                                static_cast<float>(max_force_), static_cast<float>(force_travel_ * 1000.0),
                                static_cast<float>(speed * 1000.0)};
    unsigned char payload[sizeof(payload_f)];
    memcpy(payload, payload_f, sizeof(payload_f));
    msg_t req; req.id = 0xB1; req.len = sizeof(payload); req.data = payload;
    return msg_send(&req) > 0;
  }

  void WSG50HardwareInterface::script_loop()
  {
    using clock = std::chrono::steady_clock;
    const auto logger = rclcpp::get_logger("WSG50HardwareInterface");
    const auto period = std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(1.0 / kScriptRate));
    auto next = clock::now();
    double prev_target = std::numeric_limits<double>::quiet_NaN();
    auto prev_change = clock::now();
    double target_speed = 0.0;
    auto last_timeout_log = clock::time_point{};

    std::unique_lock<std::mutex> lock(cmd_mutex_);
    while (cmd_running_)
    {
      const double target = cmd_width_;
      cmd_pending_ = false;
      lock.unlock();

      const auto now = clock::now();
      if (std::isfinite(target))
      {
        // Speed feed-forward: controllers step the command to each new goal, so estimate the target speed
        // from the successive changes, and drop it when the target stops moving.
        if (!std::isfinite(prev_target))
        {
          prev_target = target;
          prev_change = now;
        }
        else if (std::abs(target - prev_target) > 1e-5)
        {
          const double dt = std::max(std::chrono::duration<double>(now - prev_change).count(), 1.0 / kScriptRate);
          const double max_speed = wsg_.goal_speed_ / 1000.0;
          target_speed = std::clamp((target - prev_target) / dt, -max_speed, max_speed);
          prev_target = target;
          prev_change = now;
        }
        else if (std::chrono::duration<double>(now - prev_change).count() > 0.1)
        {
          target_speed = 0.0;
        }
        if (!send_script_target(target, target_speed))
        {
          RCLCPP_ERROR(logger, "Failed to send the target to the gripper script");
          cmd_failed_ = true;
        }

        const double reply_age =
          1e-9 * (std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count() - wsg_.script_reply_ns_);
        if (reply_age > kScriptTimeout && now - last_timeout_log > std::chrono::seconds(1))
        {
          last_timeout_log = now;
          RCLCPP_ERROR(logger, "No reply from the gripper script for %.1f s: is it still running on the gripper?", reply_age);
        }
      }

      next += period;
      lock.lock();
      cmd_cv_.wait_until(lock, next, [this] { return !cmd_running_; });
    }
  }

  void WSG50HardwareInterface::stop_command_thread()
  {
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      cmd_running_ = false;
    }
    cmd_cv_.notify_all();
    if (cmd_thread_.joinable())
    {
      cmd_thread_.join();
    }
  }

  std::vector<hardware_interface::StateInterface> WSG50HardwareInterface::export_state_interfaces()
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    state_interfaces.emplace_back(wsg_.name_, hardware_interface::HW_IF_POSITION, &width_state_);
    state_interfaces.emplace_back(wsg_.name_, hardware_interface::HW_IF_VELOCITY, &wsg_.speed_);
    state_interfaces.emplace_back(wsg_.name_, hardware_interface::HW_IF_EFFORT, &wsg_.force_);
    for (auto & mimic : mimics_)
    {
      state_interfaces.emplace_back(mimic.name, hardware_interface::HW_IF_POSITION, &mimic.position);
      state_interfaces.emplace_back(mimic.name, hardware_interface::HW_IF_VELOCITY, &mimic.velocity);
    }
    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface> WSG50HardwareInterface::export_command_interfaces()
  {
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    command_interfaces.emplace_back(wsg_.name_, hardware_interface::HW_IF_POSITION, &wsg_.goal_width_);
    return command_interfaces;
  }

  hardware_interface::return_type WSG50HardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration & period)
  {
    // Width / speed are read by the driver thread; the fingers follow them.
    width_state_ = std::clamp(wsg_.width_, width_min_, width_max_);
    for (auto & mimic : mimics_)
    {
      mimic.position = mimic.multiplier * width_state_ + mimic.offset;
      mimic.velocity = mimic.multiplier * wsg_.speed_;
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type WSG50HardwareInterface::write(const rclcpp::Time & time, const rclcpp::Duration & period)
  {
    // RT loop: no socket I/O and no blocking here (see command_loop()).
    if (cmd_failed_)
    {
      return hardware_interface::return_type::ERROR;
    }

    if (!std::isfinite(wsg_.goal_width_))
    {
      return hardware_interface::return_type::OK;  // no controller command yet
    }

    if (std::isnan(last_goal_position_) || std::abs(wsg_.goal_width_ - last_goal_position_) > 1e-4)
    {
      std::unique_lock<std::mutex> lock(cmd_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        return hardware_interface::return_type::OK;  // command thread busy taking a target: retry next cycle
      }
      cmd_width_ = wsg_.goal_width_;
      cmd_pending_ = true;
      lock.unlock();
      cmd_cv_.notify_one();
      last_goal_position_ = wsg_.goal_width_;
    }

    return hardware_interface::return_type::OK;
  }
  hardware_interface::CallbackReturn WSG50HardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
  {
    RCLCPP_INFO(rclcpp::get_logger("WSG50HardwareInterface"), "Deactivating WSG50");
    stop_command_thread();
    try {
      if (!wsg_.disconnect()) {
        RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "Failed to disconnect from WSG-50");
        return hardware_interface::CallbackReturn::ERROR;
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(rclcpp::get_logger("WSG50HardwareInterface"), "Exception in on_deactivate: %s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  #include "pluginlib/class_list_macros.hpp"
  PLUGINLIB_EXPORT_CLASS(wsg_50_interface::WSG50HardwareInterface, hardware_interface::SystemInterface)

}// namespace wsg_50_interface
