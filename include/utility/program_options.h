# pragma once

#include <string>

struct ProgramOptions {
    // common
    std::string config_name;
    std::string net = "eth0";
    std::string mode;
    std::string mocap_msg_version;   

    // inference related
    std::string inference_engine_type = "libtorch";
    std::string precision = "fp32";
    std::string device;

    // hands related
    std::string hands_type;
    bool hands_order_reversed = false;

    std::string topic_name;
    std::string lang;  
    bool headless = false;
    
    // log related
    bool enable_log = false;
    std::string log_name;

    bool enable_gimbal = false;
    bool enable_webctrl = false;
    bool no_default_pose = false;
    bool enable_zero_torque = false;
    bool enable_robot_ue5_control = false;
    bool enable_http_control = false;
};

