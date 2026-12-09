#include <limits>
#include "wsg_50_interface/wsg_50.hpp"
#include <rclcpp/rclcpp.hpp>

WSG50Driver::WSG50Driver()
: port_(0), local_port_(0), rate_(0.0), grasping_force_(0.0), width_(0.0), speed_(0.0), force_(0.0),
  goal_width_(std::numeric_limits<double>::quiet_NaN()), goal_speed_(0.0), finger_sensors_(false), connected_(0){}

WSG50Driver::~WSG50Driver(){}

bool WSG50Driver::connect(){
    int res_con;
    if(protocol_ == "tcp"){
        RCLCPP_INFO(rclcpp::get_logger("WSG50Driver"), "Connecting to %s:%d", ip_.c_str(), port_);
        res_con = cmd_connect_tcp(ip_.c_str(), port_);
    }
    else if(protocol_ == "udp"){
        RCLCPP_INFO(rclcpp::get_logger("WSG50Driver"), "Connecting to %s:%d:%d", ip_.c_str(), port_, local_port_);
        res_con = cmd_connect_udp(local_port_, ip_.c_str(), port_);
    }
    else{
        RCLCPP_ERROR(rclcpp::get_logger("WSG50Driver"), "Invalid protocol");
        return false;
    }

    if (res_con != 0){
        return false;
    }
    connected_ = 1;
    return true;
}

void WSG50Driver::disable_auto_updates(){
    for (unsigned char id : {0x40, 0x41, 0x43, 0x44, 0x45}) {
        unsigned char payload[3] = {0, 0, 0};
        msg_t req; req.id = id; req.len = 3; req.data = payload;
        msg_send(&req);
    }
}

bool WSG50Driver::disconnect(){
    disable_auto_updates();  // they are global to the gripper and survive the connection
    connected_ = 0;
    if (auto_update_thread_.joinable()) {
        auto_update_thread_.join();
    }
    else{
        return false;
    }
    cmd_disconnect();
    return true;
}

bool WSG50Driver::setup(){
    if (homing()){  // homing fails if the gripper is in error
        ack_fault();
        homing();
    }
    rclcpp::sleep_for(std::chrono::milliseconds(500));
    if (grasping_force_ > 0.0) {
        RCLCPP_INFO(rclcpp::get_logger("WSG50Driver"), "Setting grasping force limit to %f", grasping_force_);
        setGraspingForceLimit(grasping_force_);
    }
    if (finger_sensors_){
        if(doTare() == 0)
            RCLCPP_INFO(rclcpp::get_logger("WSG50Driver"), "Tare done");
        else
            RCLCPP_ERROR(rclcpp::get_logger("WSG50Driver"), "Tare failed");
    }
    auto_update_thread_ = std::thread(std::bind(&WSG50Driver::read_thread, this, (int)(1000.0 / rate_)));
    return true;
}

// pos in m, speed in mm/s. mode: 0 move, 1 grasp, 2 release.
int WSG50Driver::cmd(double pos, double speed, int mode){
    float goal_pos = pos * 1000.0;
    float goal_speed = speed;
    switch(mode){
        case 0:
            return move(goal_pos, goal_speed, false, false);
        case 1:
            return grasp(goal_pos, goal_speed, true);
        case 2:
            return release(goal_pos, goal_speed, true);
        default:
            RCLCPP_ERROR(rclcpp::get_logger("WSG50Driver"), "Invalid mode");
            return -1;
    }
}

void WSG50Driver::read_thread(int interval_ms){
    // Requests are sent without waiting for the reply: this thread is the only reader.
    disable_auto_updates();  // left over by a previous session
    if (auto_update_ms_ > 0) interval_ms = auto_update_ms_;
    for (unsigned char id : auto_update_ids_) {
        unsigned char payload[3] = {0x01, (unsigned char)(interval_ms & 0xff), (unsigned char)((interval_ms >> 8) & 0xff)};
        msg_t req; req.id = id; req.len = 3; req.data = payload;
        msg_send(&req);
    }
    int res;
    msg_t msg; msg.id = 0; msg.data = 0; msg.len = 0;

    while(connected_ == 1){
        msg_free(&msg);
        res = msg_receive(&msg);
        if (res < 0 || msg.len < 2) {
            continue;
        }

        float val = 0.0;
        status_t status = cmd_get_response_status(msg.data);

        // Script reply: u16 status, u8 grasping state, u8 blocked, u8 busy, u8 mode,
        // f32 width [mm], speed [mm/s], force [N], force limit [N], contact width [mm], loop counter
        if (msg.id >= 0xB0 && msg.id <= 0xB5) {
            script_status_ = status;
            if (msg.len >= 26) {
                grasp_state_ = msg.data[2];
                script_mode_ = msg.data[5];
                width_ = convert(&msg.data[6]) / 1000.0;
                width_received_ = true;
                speed_ = convert(&msg.data[10]) / 1000.0;
                force_ = convert(&msg.data[14]);
                const float contact = convert(&msg.data[22]);
                script_contact_ = contact < 0.0f ? -1.0 : contact / 1000.0;
                script_reply_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
            }
            continue;
        }

        if (msg.id >= 0x43 && msg.id <= 0x45 && msg.len == 6) {
            if (status != E_SUCCESS) {
                continue;
            }
            val = convert(&msg.data[2]);
        }
        if (msg.id == 0x40 && msg.len == 6 && status == E_SUCCESS) {
            system_flags_ = (uint32_t)msg.data[2] | ((uint32_t)msg.data[3] << 8) | ((uint32_t)msg.data[4] << 16) | ((uint32_t)msg.data[5] << 24);
            continue;
        }
        if (msg.id == 0x41 && msg.len >= 3 && status == E_SUCCESS) {
            grasp_state_ = msg.data[2];
            continue;
        }

        switch (msg.id) {
            case 0x43:  // opening width
                width_ = val / 1000.0;
                width_received_ = true;
                break;
            case 0x44:  // speed
                speed_ = val / 1000.0;
                break;
            case 0x45:  // force
                force_ = val;
                break;
        }
    }
}
