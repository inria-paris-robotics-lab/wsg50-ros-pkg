#ifndef WSG_50_HPP
#define WSG_50_HPP

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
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



#define GRIPPER_MIN_OPEN 2.0 // unit: mm
#define GRIPPER_MAX_OPEN 110.0
#define GRIPPER_MIN_SPEED 0.0
#define GRIPPER_MAX_SPEED 420.0
#define GRIPPER_WIDTH_THRESHOLD 1.0


#define GRIPPER_MIN_OPEN 2.0
#define GRIPPER_MAX_OPEN 110.0


// Grasping states (command 0x41) and system state flags (0x40), WSG firmware 4.x.
enum { GRASP_STATE_IDLE = 0, GRASP_STATE_GRASPING = 1, GRASP_STATE_NO_PART = 2, GRASP_STATE_PART_LOST = 3,
       GRASP_STATE_HOLDING = 4, GRASP_STATE_RELEASING = 5, GRASP_STATE_POSITIONING = 6, GRASP_STATE_ERROR = 7 };
constexpr uint32_t WSG_SF_MOVING = 1u << 1;
constexpr uint32_t WSG_SF_FAST_STOP = 1u << 12;

class WSG50Driver{
    public:
        std::string ip_, name_,protocol_;
        int port_,local_port_;
        double rate_;
        double grasping_force_;
        double width_, speed_, force_;
        double goal_width_, goal_speed_;
        bool finger_sensors_;
        std::thread auto_update_thread_;
        int connected_;

        // Pushed by the gripper (auto-update, decoded in read_thread): grasping state (0x41, see
        // GRASP_STATE_*) and system state flags (0x40, see SF_*). -1 / 0 until the first message.
        std::atomic<int> grasp_state_{-1};
        std::atomic<uint32_t> system_flags_{0};

        // Replies of the teleop_*.lua gripper scripts (custom commands 0xB0-0xB5, see wsg_50_driver/scripts):
        // steady-clock time of the last valid reply (0: none yet), its status (E_CMD_UNKNOWN: script not
        // running), script control mode and contact width [m] (< 0: none).
        // Automatic updates requested by read_thread (ids) and their period [ms] (0: 1000 / rate_). Script mode
        // keeps only the width: every auto-update costs gripper CPU, shared with the script's control loop.
        std::vector<unsigned char> auto_update_ids_{0x43, 0x44, 0x45, 0x40, 0x41};
        int auto_update_ms_ = 0;
        std::atomic<bool> width_received_{false};  // a measured width arrived since connect()
        std::atomic<int64_t> script_reply_ns_{0};
        std::atomic<int> script_status_{-1};
        std::atomic<int> script_mode_{-1};
        std::atomic<double> script_contact_{-1.0};


        WSG50Driver();
        ~WSG50Driver();

        // Connexion / déconnexion
        bool connect();
        bool setup();
        bool disconnect();

        // Commandes principales
        int cmd(double pos, double speed,int mode);
    
        void read_thread(int interval_ms);
        void disable_auto_updates();
  
};



#endif