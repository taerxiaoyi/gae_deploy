// ========== src/config/EmanRobotConfig.cpp ==========
#include "config/EmanRobotConfig.h"

inline std::string get_optional_string(const YAML::Node& node, const std::string& key, const std::string& default_val = "") {
    return (node[key] && node[key].IsScalar()) ? node[key].as<std::string>() : default_val;
}

inline HandConfig loadHandConfigFromNode(const YAML::Node& node, const BodyParts body_parts_) {
    HandConfig config;
    config.hand_id  = node["id"].as<int>();

    const auto& kpl = node["kps"]["left"].as<std::vector<float>>();
    const auto& kpr = node["kps"]["right"].as<std::vector<float>>();
    const auto& kdl = node["kds"]["left"].as<std::vector<float>>();
    const auto& kdr = node["kds"]["right"].as<std::vector<float>>();

    config.kp_left  = Eigen::Map<const Eigen::VectorXf>(kpl.data(), kpl.size());
    config.kp_right = Eigen::Map<const Eigen::VectorXf>(kpr.data(), kpr.size());
    config.kd_left  = Eigen::Map<const Eigen::VectorXf>(kdl.data(), kdl.size());
    config.kd_right = Eigen::Map<const Eigen::VectorXf>(kdr.data(), kdr.size());

    config.left_cmd_topic    = get_optional_string(node, "left_lowcmd_topic");
    config.right_cmd_topic   = get_optional_string(node, "right_lowcmd_topic");
    config.left_state_topic  = get_optional_string(node, "left_lowstate_topic");
    config.right_state_topic = get_optional_string(node, "right_lowstate_topic");

    // add hands logical
    config.hands_num          = config.kp_left.size() + config.kp_right.size();
    config.left_hand_num_dof  = config.kp_left.size();
    config.right_hand_num_dof = config.kp_right.size();

    int left_leg_size = body_parts_.left_leg_size;
    int right_leg_size = body_parts_.right_leg_size;
    int torso_size = body_parts_.torso_size;
    int left_arm_size = body_parts_.left_arm_size;
    int right_arm_size = body_parts_.right_arm_size;

    int leg_size = left_leg_size + right_leg_size;
    int leg_torso_size = leg_size + torso_size;
    int robot_dof = leg_torso_size + left_arm_size + right_arm_size;
    int size = leg_torso_size + left_arm_size + config.left_hand_num_dof  + right_arm_size + config.right_hand_num_dof;
    config.joint_concat_index.resize(size);

    int idx = 0;
    for (int i = 0; i < left_leg_size; ++i) config.joint_concat_index(idx++) = i;   // [0,6)
    for (int i = left_leg_size; i < leg_size; ++i) config.joint_concat_index(idx++) = i;  // [6,12)
    for (int i = leg_size; i < leg_torso_size; ++i) config.joint_concat_index(idx++) = i; // [12,15)
    for (int i = leg_torso_size; i < leg_torso_size + left_arm_size; ++i) config.joint_concat_index(idx++) = i; // [15,22)
    for (int i = robot_dof; i < robot_dof + config.left_hand_num_dof ; ++i) config.joint_concat_index(idx++) = i;   // [29,29+L)
    for (int i = leg_torso_size + left_arm_size; i < robot_dof; ++i) config.joint_concat_index(idx++) = i;   // [22,29)
    for (int i = robot_dof + config.left_hand_num_dof ; i < robot_dof + config.left_hand_num_dof  + config.right_hand_num_dof; ++i)   // [29+L,29+L+R)
        config.joint_concat_index(idx++) = i;

    // construct skeleton index
    std::vector<int> skeleton_vec;
    for (int i = 0; i < left_leg_size; ++i) skeleton_vec.push_back(i);
    for (int i = left_leg_size; i < leg_size; ++i) skeleton_vec.push_back(i);
    for (int i = leg_size; i < leg_torso_size; ++i) skeleton_vec.push_back(i);
    for (int i = leg_torso_size; i < leg_torso_size + left_arm_size; ++i) skeleton_vec.push_back(i);
    for (int i = leg_torso_size + left_arm_size + config.left_hand_num_dof; i < leg_torso_size + left_arm_size + config.left_hand_num_dof + right_arm_size; ++i)
        skeleton_vec.push_back(i);

    // construct hands index
    std::vector<int> hands_vec;
    for (int i = leg_torso_size + left_arm_size; i < leg_torso_size + left_arm_size + config.left_hand_num_dof; ++i)
        hands_vec.push_back(i);
    for (int i = leg_torso_size + left_arm_size + config.left_hand_num_dof + right_arm_size; i < leg_torso_size + left_arm_size + config.left_hand_num_dof + right_arm_size + config.right_hand_num_dof; ++i)
        hands_vec.push_back(i);

    // convert into Eigen::VectorXi
    config.joint_split_index["skeleton"] = Eigen::Map<Eigen::VectorXi>(skeleton_vec.data(), skeleton_vec.size());
    config.joint_split_index["hands"]    = Eigen::Map<Eigen::VectorXi>(hands_vec.data(), hands_vec.size());

    return config;  
}

EmanRobotConfig::EmanRobotConfig(const std::string& yaml_path)
    : BaseRobotConfig(yaml_path)
{   
    // basic parameters
    body_parts.left_leg_size    = root_["body_parts"]["left_leg_size"].as<int>();
    body_parts.right_leg_size   = root_["body_parts"]["right_leg_size"].as<int>();
    body_parts.torso_size       = root_["body_parts"]["torso_size"].as<int>();
    body_parts.left_arm_size    = root_["body_parts"]["left_arm_size"].as<int>();
    body_parts.right_arm_size   = root_["body_parts"]["right_arm_size"].as<int>();
    root_height                 = root_["root_height"].as<float>();
    num_actions                 = root_["num_actions"].as<int>();
    simulation_dt               = root_["simulation_dt"].as<float>();
    control_decimation          = root_["control_decimation"].as<int>();
    print_interval              = root_["print_interval"].as<int>();
    policy_dt                   = simulation_dt * control_decimation;
    robot_id                    = root_["robot_id"].as<int>();
    domain_id                   = root_["domain_id"].as<int>();
    mocap_domain_id             = root_["mocap_domain_id"].as<int>();
    hands_type                  = root_["hands_type"].as<std::string>();
    
    // kp kd
    const auto& kps = root_["kps"].as<std::vector<float>>();
    const auto& kds = root_["kds"].as<std::vector<float>>();
    kP = Eigen::Map<const Eigen::VectorXf>(kps.data(), kps.size());
    kD = Eigen::Map<const Eigen::VectorXf>(kds.data(), kds.size());

    // default angles
    const auto& default_joint_pos_vec  = root_["default_joint_pos"].as<std::vector<float>>();
    const auto& crouch_joint_pos_vec   = root_["crouch_joint_pos"].as<std::vector<float>>();
    default_angles = Eigen::Map<const Eigen::VectorXf>(default_joint_pos_vec.data(), default_joint_pos_vec.size());
    crouch_angles  = Eigen::Map<const Eigen::VectorXf>(crouch_joint_pos_vec.data(), crouch_joint_pos_vec.size());

    // custom params
    robot_name                      = root_["robot_name"].as<std::string>();
    gamepad_type                    = root_["gamepad_type"].as<std::string>();
    msg_type                        = root_["msg_type"].as<std::string>();
    imu_type                        = root_["imu_type"].as<std::string>();
    lowcmd_topic                    = root_["lowcmd_topic"].as<std::string>();
    lowstate_topic                  = root_["lowstate_topic"].as<std::string>();
    unitree_lowcmd_topic            = root_["unitree_lowcmd_topic"].as<std::string>();
    unitree_lowstate_topic          = root_["unitree_lowstate_topic"].as<std::string>();
    mujoco_lowcmd_topic             = root_["mujoco_lowcmd_topic"].as<std::string>();
    mujoco_lowstate_topic           = root_["mujoco_lowstate_topic"].as<std::string>();
    mocap_ue5_topic                 = root_["mocap_ue5_topic"].as<std::string>();
    mocap_ue5_hands_topic           = root_["mocap_ue5_hands_topic"].as<std::string>();
    mocap_ue5_cmd_topic             = root_["mocap_ue5_cmd_topic"].as<std::string>();
    mujoco_keypoints_topic          = root_["mujoco_keypoints_topic"].as<std::string>();
#if USE_WEBCTRL
    mocap_ue5_web_topic             = root_["mocap_ue5_web_topic"].as<std::string>();
    web_cmds_topic                  = root_["web_cmds_topic"].as<std::string>();
    web_cmds_response_topic         = root_["web_cmds_response_topic"].as<std::string>();
    spec_cmds_topic                 = root_["spec_cmds_topic"].as<std::string>();
    spec_cmds_response_topic        = root_["spec_cmds_response_topic"].as<std::string>();
    model_switch_topic              = root_["model_switch_topic"].as<std::string>();
    model_switch_response_topic     = root_["model_switch_response_topic"].as<std::string>();
    fault_code_topic                = root_["fault_code_topic"].as<std::string>();
    inference_topic                 = root_["inference_topic"].as<std::string>();
    log_gae_topic                   = root_["log_gae_topic"].as<std::string>();
#endif
    body_pose_topic                 = root_["body_pose_topic"].as<std::string>();
    actor_joint_names               = root_["actor_joint_names"].as<std::vector<std::string>>();
    env_joint_names                 = root_["env_joint_names"].as<std::vector<std::string>>();

    // construct actor2env map
    actor2env.resize(env_joint_names.size());
    for (size_t i = 0; i < env_joint_names.size(); ++i) {
        const auto& name = env_joint_names[i];
        auto it = std::find(actor_joint_names.begin(), actor_joint_names.end(), name);
        if (it == actor_joint_names.end()) {
            throw std::runtime_error("[EmanRobotConfig.Const] env_joint '" + name + "' not found in actor_joint_names.");
        }
        actor2env[i] = static_cast<int>(std::distance(actor_joint_names.begin(), it));
    }

    // construct env2actor map
    env2actor.resize(actor_joint_names.size());
    for (size_t i = 0; i < actor_joint_names.size(); ++i) {
        const auto& name = actor_joint_names[i];
        auto it = std::find(env_joint_names.begin(), env_joint_names.end(), name);
        if (it == env_joint_names.end()) {
            throw std::runtime_error("[EmanRobotConfig.Const] actor_joint '" + name + "' not found in env_joint_names.");
        }
        env2actor[i] = static_cast<int>(std::distance(env_joint_names.begin(), it));
    }

    // get hands config
    const YAML::Node& hands_node = root_["hands"];
    for (const auto& it : hands_node) {
        const std::string name = it.first.as<std::string>();
        const auto& node       = it.second;
        hand_map[name]         = loadHandConfigFromNode(node, body_parts);
    }

    // task registers
    for (const auto& node : root_["task_registers"]) {
        if (!node["task"] || !node["key"]) continue;
        std::string task_name = node["task"].as<std::string>();
        std::string key_str = node["key"].as<std::string>();
        if (key_str.empty()) continue;
        char key = key_str[0];
        task_registers.emplace_back(task_name, key);
    }

    // log related
    enable_log = root_["enable_log"].as<bool>();
    log_name   = root_["log_name"].as<std::string>();

    enable_mocap_cmd_control         = root_["enable_mocap_cmd_control"].as<bool>();
    enable_sim2real_keyboard_control = root_["enable_sim2real_keyboard_control"].as<bool>();
}
