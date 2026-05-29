# pragma once

#include <string>

struct ProgramOptions {
    // common
    std::string config_name;
    std::string net;
    std::string mode;

    // inference related
    std::string inference_engine_type;
    std::string precision;
    std::string device;

    // hands related
    std::string hands_type;
    bool hands_order_reversed;

    std::string topic_name;
    std::string lang;  
    bool headless;
    
    // log related
    bool enable_log;
    std::string log_name;

    bool enable_gimbal;
    bool enable_webctrl;
    bool no_default_pose;
    bool enable_robot_ue5_control;
};

