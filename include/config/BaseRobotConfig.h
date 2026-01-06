// ===== include/config/BaseRobotConfig.h =====
#pragma once

#include <string>
#include <Eigen/Dense>
#include <unordered_map>
#include <yaml-cpp/yaml.h>
#include "utility/logger.h"
#include "utility/project_path_resolver.h"

struct HandConfig {
    Eigen::VectorXf kp_left, kp_right;
    Eigen::VectorXf kd_left, kd_right;

    std::string left_cmd_topic    = "";
    std::string right_cmd_topic   = "";
    std::string left_state_topic  = "";
    std::string right_state_topic = "";

    // custom hands related
    int hands_num          = 0;
    int left_hand_num_dof  = 0;
    int right_hand_num_dof = 0;
    Eigen::VectorXi joint_concat_index;
    std::unordered_map<std::string, Eigen::VectorXi> joint_split_index;
};

class BaseRobotConfig {
public:
    virtual ~BaseRobotConfig() = default;
    int num_actions, control_decimation, print_interval;
    float simulation_dt, policy_dt;

    Eigen::VectorXf kP, kD;
    Eigen::VectorXf default_angles, crouch_angles;
    Eigen::Vector3f cmd_init, cmd_scale, max_cmd;

    float ang_vel_scale, dof_vel_scale, dof_pos_scale;
    float action_scale, obs_scale_action;

    std::string xml_path, xml_with_hand_path;
    std::string robot_name;

    // eman
    std::string msg_type, imu_type;
    std::string lowcmd_topic, lowstate_topic;
    std::string unitree_lowcmd_topic, unitree_lowstate_topic;
    std::string mujoco_lowcmd_topic, mujoco_lowstate_topic;
    std::string mocap_ue5_topic, mujoco_keypoints_topic;
    std::string web_cmds_topic;
    std::string web_cmds_response_topic;
    std::string spec_cmds_topic;
    std::string spec_cmds_response_topic;
    std::string model_switch_topic;
    std::string model_switch_response_topic;
    std::string fault_code_topic;
    std::string inference_topic;
    std::string log_gae_topic;
    std::string body_pose_topic;
    std::string gamepad_type;
    float obs_scale_projected_gravity_b;
    std::vector<std::string> actor_joint_names, env_joint_names;
    std::vector<int> actor2env, env2actor;
    int domain_id, mocap_domain_id;

    // hands related
    std::unordered_map<std::string, HandConfig> hand_map;

    std::vector<std::pair<std::string, char>> task_registers;

    // log related
    bool enable_log;
    std::string log_name;

    virtual float getPolicyDt() const = 0;
};
