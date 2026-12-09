#ifndef WSG_50_HPP
#define WSG_50_HPP

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <atomic>
#include <vector>
#include <cstdint>
#include <thread>
#include <chrono>

#include "wsg_50_driver/common.h"
#include "wsg_50_driver/cmd.h"
#include "wsg_50_driver/msg.h"
#include "wsg_50_driver/functions.h"

#include <rclcpp/rclcpp.hpp>

// Grasping states (0x41) and system state flags (0x40), WSG firmware 4.x.
enum { GRASP_STATE_IDLE = 0, GRASP_STATE_GRASPING = 1, GRASP_STATE_NO_PART = 2, GRASP_STATE_PART_LOST = 3,
       GRASP_STATE_HOLDING = 4, GRASP_STATE_RELEASING = 5, GRASP_STATE_POSITIONING = 6, GRASP_STATE_ERROR = 7 };
constexpr uint32_t WSG_SF_MOVING = 1u << 1;
constexpr uint32_t WSG_SF_FAST_STOP = 1u << 12;

class WSG50Driver{
    public:
        std::string ip_, name_, protocol_;
        int port_, local_port_;
        double rate_;
        double grasping_force_;
        double width_, speed_, force_;
        double goal_width_, goal_speed_;
        bool finger_sensors_;
        std::thread auto_update_thread_;
        int connected_;

        // Updated by read_thread from the gripper auto-updates. -1 / 0 until the first message.
        std::atomic<int> grasp_state_{-1};
        std::atomic<uint32_t> system_flags_{0};

        // Auto-update period in ms (0: 1000 / rate_). Each auto-update costs gripper CPU, shared with the Lua script.
        std::vector<unsigned char> auto_update_ids_{0x43, 0x44, 0x45, 0x40, 0x41};
        int auto_update_ms_ = 0;
        std::atomic<bool> width_received_{false};

        // Last reply of the teleop_*.lua script: steady-clock time (0: none), status, mode, contact width [m] (< 0: none).
        std::atomic<int64_t> script_reply_ns_{0};
        std::atomic<int> script_status_{-1};
        std::atomic<int> script_mode_{-1};
        std::atomic<double> script_contact_{-1.0};

        WSG50Driver();
        ~WSG50Driver();

        bool connect();
        bool setup();
        bool disconnect();

        int cmd(double pos, double speed, int mode);

        void read_thread(int interval_ms);
        void disable_auto_updates();
};

#endif
