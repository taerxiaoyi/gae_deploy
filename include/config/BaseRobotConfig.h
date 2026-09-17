// config/BaseRobotConfig.h
#pragma once

#include <string>
#include <stdexcept>
#include <Eigen/Dense>
#include <unordered_map>
#include <yaml-cpp/yaml.h>
#include "utility/logger.h"
#include "utility/program_options.h"
#include "utility/project_path_resolver.h"

struct HandConfig {
    std::string hands_type = "";
    Eigen::VectorXf kp_left, kp_right;
    Eigen::VectorXf kd_left, kd_right;

    std::string left_cmd_topic    = "";
    std::string right_cmd_topic   = "";
    std::string left_state_topic  = "";
    std::string right_state_topic = "";

    // custom hands related
    int hand_id            = 0;
    int hands_num          = 0;
    int left_hand_num_dof  = 0;
    int right_hand_num_dof = 0;
    Eigen::VectorXi joint_concat_index;
    std::unordered_map<std::string, Eigen::VectorXi> joint_split_index;
    bool reversed = false;
};

struct RobotConfig {
    std::string robot_type = "";
    std::vector<std::string> body_names, track_keypoints_names, left_wrist_names, right_wrist_names;
    Eigen::VectorXi dst_idx, src_idx, mocap15_idx, mocap23_idx;
    int body_size, id;
    std::string robot_state_topic        = "";
    std::string robot_state_switch_topic = "";
    int robot_state_domain_id = 0;
};

struct GimbalConfig {
    std::string gimbal_type = "";
    int id;
    std::string head_gimbal_cmd_topic = "";
};

struct HttpControlConfig {
    int port;
    std::string bind_address, access_token;
};

struct WebGateWayConfig {
    int port;
    std::string web_dir_path, bind_address, access_token;
};

class BaseRobotConfig {
public:
    BaseRobotConfig(const std::string& yaml_path);
    const YAML::Node& raw() const;
    virtual ~BaseRobotConfig() = default;
    virtual float getPolicyDt() const;
    void resolvePathsWithBaseDir(YAML::Node& node) const;
    YAML::Node getTaskNode(const std::string& task_name) const;
    std::string getXMLPath(const std::string& hands_type) const;
    void checkHandTypeValidity(const std::string& hands_type) const;
    HandConfig getHandsConfig(const std::string& hands_type) const;
    RobotConfig getRobotConfig(const std::string& robot_type) const;
    GimbalConfig getHeadGimbalConfig(const std::string& head_gimbal_type) const;
    HttpControlConfig getHttpControlConfig() const;
    WebGateWayConfig getWebGateWayConfig() const;
    HttpControlConfig getLocalControlConfig() const;
    HttpControlConfig getSubMocapConfig() const;
    YAML::Node mergeNode(const YAML::Node& parent, const YAML::Node& child) const;
    YAML::Node getBodyPartsDofNode() const;

    int num_actions, control_decimation, print_interval;
    float simulation_dt, policy_dt, root_height, hands_control_hz, head_gimbal_control_hz, body_pose_pub_hz, model_heart_pub_hz, GAE_status_pub_hz;
    Eigen::VectorXf kP, kD, default_angles, crouch_angles;
    std::string robot_name, hands_type, head_gimbal_type;

    // eman
    std::string msg_type, imu_type, target_robot_state;
    std::string personal_topic_suffix;
    std::string lowcmd_topic, lowstate_topic;
    std::string robot_lowcmd_topic, robot_lowstate_topic;
    std::string mujoco_lowcmd_topic, mujoco_lowstate_topic;
    std::string bridge_lowcmd_topic, bridge_lowstate_topic;
    std::string mocap_ue5_msg_version;
    std::string mocap_ue5_topic, mocap_local_topic, mocap_ue5_response_topic, mocap_ue5_cmd_topic, robot_ue5_topic, mujoco_keypoints_topic;
    std::string mocap_ue5_hands_topic, hands_state_topic, hands_cmd_topic;
    std::string mocap_ue5_head_gimbal_topic;

    // collection
    bool enable_collection_pub;
    std::string collection_body_frame_topic, collection_hands_frame_topic;
    
    // webctrl related
    std::string mocap_ue5_web_topic, mocap_ue5_web_response_topic, web_cmds_topic, web_cmds_response_topic;
    std::string mocap_ue5_hands_web_topic, hands_state_web_topic, hands_cmd_web_topic, mocap_ue5_head_gimbal_web_topic;
    std::string spec_cmds_topic, spec_cmds_response_topic;
    std::string model_switch_topic, model_switch_response_topic;
    std::string model_list_topic, model_list_response_topic;
    std::string fault_code_topic, inference_topic, log_gae_topic;
    std::string model_heart_topic;
    std::string GAE_status_topic;
    std::string body_pose_topic;
    std::string robot_ue5_web_topic;

    bool enable_webctrl = false;
    std::string gamepad_type;
    std::vector<std::string> actor_joint_names, env_joint_names, valid_gamepad_type;
    std::vector<int> actor2env, env2actor;
    int robot_id, domain_id, mocap_domain_id, local_mocap_domain_id;

    // hands related
    std::unordered_map<std::string, HandConfig> hand_map;
    bool normalize_hands_input, hands_order_reversed;
    // robot related
    std::unordered_map<std::string, RobotConfig> robot_map;
    std::vector<std::pair<std::string, char>> task_registers;
    // robot related
    std::unordered_map<std::string, GimbalConfig> gimbal_map;

    // log related
    bool enable_log, enable_print_log;
    std::string log_path, log_name;

    // control related
    bool enable_sim2real_keyboard_control, enable_mocap_cmd_control, enable_robot_ue5_control, 
         enable_head_gimbal_control, 
         enable_zero_torque_state, enable_move_to_default_pose, enable_auto_enter_policy, enable_keep_init_dof_pos,
         enable_shutdown_motion_service, enable_warmup_imitate_self_mocap;

    // terminal related 
    ProgramOptions terminal_config;
    
    // http control
    bool enable_http_control = false;
    HttpControlConfig http_control;
    HttpControlConfig local_control;
    HttpControlConfig sub_mocap;

    // webgateway
    WebGateWayConfig web_gateway;

protected:
    YAML::Node root_;

private:
    void checkRequiredChild(const YAML::Node& parent,
                            const YAML::Node& child,
                            const std::string& yaml_path);
    bool hasPath(const YAML::Node& node, const std::string& path) const;
};
