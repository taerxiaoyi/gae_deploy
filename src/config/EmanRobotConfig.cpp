// ========== src/config/EmanRobotConfig.cpp ==========
#include "config/EmanRobotConfig.h"

static std::string get_optional_string(const YAML::Node& node, const std::string& key, const std::string& default_val = "") {
    return (node[key] && node[key].IsScalar()) ? node[key].as<std::string>() : default_val;
}

inline int get_optional_int(const YAML::Node& node, const std::string& key, const int& default_val = 0) {
    return (node[key] && node[key].IsScalar()) ? node[key].as<int>() : default_val;
}

static std::string add_topic_suffix(std::string topic, const std::string& suffix) {
    if (!topic.empty()) topic += suffix;
    return topic;
}

HandConfig EmanRobotConfig::loadHandConfigFromNode(const YAML::Node& node, const std::string& name) {
    HandConfig config;
    config.hands_type = name;
    config.hand_id    = node["id"].as<int>();

    const auto& kpl   = node["kps"]["left"].as<std::vector<float>>();
    const auto& kpr   = node["kps"]["right"].as<std::vector<float>>();
    const auto& kdl   = node["kds"]["left"].as<std::vector<float>>();
    const auto& kdr   = node["kds"]["right"].as<std::vector<float>>();

    config.kp_left    = Eigen::Map<const Eigen::VectorXf>(kpl.data(), kpl.size());
    config.kp_right   = Eigen::Map<const Eigen::VectorXf>(kpr.data(), kpr.size());
    config.kd_left    = Eigen::Map<const Eigen::VectorXf>(kdl.data(), kdl.size());
    config.kd_right   = Eigen::Map<const Eigen::VectorXf>(kdr.data(), kdr.size());

    config.left_cmd_topic    = add_topic_suffix(get_optional_string(node, "left_lowcmd_topic"), personal_topic_suffix);
    config.right_cmd_topic   = add_topic_suffix(get_optional_string(node, "right_lowcmd_topic"), personal_topic_suffix);
    config.left_state_topic  = add_topic_suffix(get_optional_string(node, "left_lowstate_topic"), personal_topic_suffix);
    config.right_state_topic = add_topic_suffix(get_optional_string(node, "right_lowstate_topic"), personal_topic_suffix);

    // add hands logical
    config.hands_num          = config.kp_left.size() + config.kp_right.size();
    config.left_hand_num_dof  = config.kp_left.size();
    config.right_hand_num_dof = config.kp_right.size();

    // get robot body parts dof info
    YAML::Node body_parts_node = getBodyPartsDofNode();
    int left_leg_dof    = body_parts_node["left_leg_dof"].as<int>();
    int right_leg_dof   = body_parts_node["right_leg_dof"].as<int>();
    int torso_dof       = body_parts_node["torso_dof"].as<int>();
    int left_arm_dof    = body_parts_node["left_arm_dof"].as<int>();
    int right_arm_dof   = body_parts_node["right_arm_dof"].as<int>();

    int legs_dof        = left_leg_dof + right_leg_dof;
    int leg_torso_dof   = legs_dof + torso_dof;
    int robot_dof       = leg_torso_dof + left_arm_dof + right_arm_dof;
    int robot_hands_dof = leg_torso_dof + left_arm_dof + config.left_hand_num_dof  + right_arm_dof + config.right_hand_num_dof;
    config.joint_concat_index.resize(robot_hands_dof);

    int idx = 0;
    for (int i = 0; i < left_leg_dof; ++i) config.joint_concat_index(idx++) = i;   // [0, left_leg)
    for (int i = left_leg_dof; i < legs_dof; ++i) config.joint_concat_index(idx++) = i;  // [left_leg, legs)
    for (int i = legs_dof; i < leg_torso_dof; ++i) config.joint_concat_index(idx++) = i; // [legs, legs + torso)
    for (int i = leg_torso_dof; i < leg_torso_dof + left_arm_dof; ++i) config.joint_concat_index(idx++) = i; // [legs + torso, legs + torso + left_arm)
    for (int i = robot_dof; i < robot_dof + config.left_hand_num_dof ; ++i) config.joint_concat_index(idx++) = i;   // [robot_dof, robot_dof+L)
    for (int i = leg_torso_dof + left_arm_dof; i < robot_dof; ++i) config.joint_concat_index(idx++) = i;   // [legs + torso + left_arm, robot_dof)
    for (int i = robot_dof + config.left_hand_num_dof ; i < robot_dof + config.left_hand_num_dof  + config.right_hand_num_dof; ++i)   // [robot_dof + L, robot_dof + L + R)
        config.joint_concat_index(idx++) = i;

    // construct skeleton index
    std::vector<int> skeleton_vec;
    for (int i = 0; i < left_leg_dof; ++i) skeleton_vec.push_back(i);
    for (int i = left_leg_dof; i < legs_dof; ++i) skeleton_vec.push_back(i);
    for (int i = legs_dof; i < leg_torso_dof; ++i) skeleton_vec.push_back(i);
    for (int i = leg_torso_dof; i < leg_torso_dof + left_arm_dof; ++i) skeleton_vec.push_back(i);
    for (int i = leg_torso_dof + left_arm_dof + config.left_hand_num_dof; i < leg_torso_dof + left_arm_dof + config.left_hand_num_dof + right_arm_dof; ++i)
        skeleton_vec.push_back(i);

    // construct hands index
    std::vector<int> hands_vec;
    for (int i = leg_torso_dof + left_arm_dof; i < leg_torso_dof + left_arm_dof + config.left_hand_num_dof; ++i)
        hands_vec.push_back(i);
    for (int i = leg_torso_dof + left_arm_dof + config.left_hand_num_dof + right_arm_dof; i < leg_torso_dof + left_arm_dof + config.left_hand_num_dof + right_arm_dof + config.right_hand_num_dof; ++i)
        hands_vec.push_back(i);

    // convert into Eigen::VectorXi
    config.joint_split_index["skeleton"] = Eigen::Map<Eigen::VectorXi>(skeleton_vec.data(), skeleton_vec.size());
    config.joint_split_index["hands"]    = Eigen::Map<Eigen::VectorXi>(hands_vec.data(), hands_vec.size());

    config.reversed = node["reversed"].as<bool>();

    return config;  
}

RobotConfig EmanRobotConfig::loadRobotConfigFromNode(const YAML::Node& node, const std::string& name) {
    RobotConfig config;
    config.robot_type = name;

    // ---------- string list ----------
    config.body_names               = node["body_names"].as<std::vector<std::string>>();
    config.track_keypoints_names    = node["track_keypoints_names"].as<std::vector<std::string>>();
    config.left_wrist_names         = node["left_wrist_names"].as<std::vector<std::string>>();
    config.right_wrist_names        = node["right_wrist_names"].as<std::vector<std::string>>();
    config.id                       = node["id"].as<int>();
    config.robot_state_topic        = add_topic_suffix(get_optional_string(node, "robot_state_topic"), personal_topic_suffix);
    config.robot_state_switch_topic = add_topic_suffix(get_optional_string(node, "robot_state_switch_topic"), personal_topic_suffix);
    config.robot_state_domain_id    = get_optional_int(node, "robot_state_domain_id");

    // ---------- int list -> Eigen ----------
    auto dst_vec     = node["dst_idx"].as<std::vector<int>>();
    auto src_vec     = node["src_idx"].as<std::vector<int>>();
    auto mocap15_vec = node["mocap15_idx"].as<std::vector<int>>();
    auto mocap23_vec = node["mocap23_idx"].as<std::vector<int>>();

    config.dst_idx     = Eigen::VectorXi::Map(dst_vec.data(), dst_vec.size());
    config.src_idx     = Eigen::VectorXi::Map(src_vec.data(), src_vec.size());
    config.mocap15_idx = Eigen::VectorXi::Map(mocap15_vec.data(), mocap15_vec.size());
    config.mocap23_idx = Eigen::VectorXi::Map(mocap23_vec.data(), mocap23_vec.size());

    config.body_size = config.body_names.size();

    return config;  
}

GimbalConfig EmanRobotConfig::loadGimbalConfigFromNode(const YAML::Node& node, const std::string& name) {
    GimbalConfig config;
    config.gimbal_type = name;

    // ---------- string list ----------
    config.id                    = node["id"].as<int>();
    config.head_gimbal_cmd_topic = add_topic_suffix(get_optional_string(node, "head_gimbal_cmd_topic"), personal_topic_suffix);

    return config;  
}

EmanRobotConfig::EmanRobotConfig(const std::string& yaml_path)
    : BaseRobotConfig(yaml_path)
{   
    // basic parameters
    num_actions                 = root_["num_actions"].as<int>();
    simulation_dt               = root_["simulation_dt"].as<float>();
    control_decimation          = root_["control_decimation"].as<int>();
    hands_control_hz            = root_["hands_control_hz"].as<float>();
    head_gimbal_control_hz      = root_["head_gimbal_control_hz"].as<float>();
    body_pose_pub_hz            = root_["body_pose_pub_hz"].as<float>();
    model_heart_pub_hz          = root_["model_heart_pub_hz"].as<float>();
    GAE_status_pub_hz           = root_["GAE_status_pub_hz"].as<float>();
    print_interval              = root_["print_interval"].as<int>();
    policy_dt                   = simulation_dt * control_decimation;
    robot_id                    = root_["robot_id"].as<int>();
    domain_id                   = root_["domain_id"].as<int>();
    mocap_domain_id             = root_["mocap_domain_id"].as<int>();
    local_mocap_domain_id       = root_["local_mocap_domain_id"].as<int>();
    hands_type                  = root_["hands_type"].as<std::string>();
    head_gimbal_type            = root_["head_gimbal_type"].as<std::string>();
    root_height                 = root_["root_height"].as<float>();

    // HTTP control
    enable_http_control       = root_["enable_http_control"].as<bool>();
    const YAML::Node& control = root_["http_control"];
    http_control.bind_address = control["bind_address"].as<std::string>();
    http_control.port         = control["port"].as<int>();
    http_control.access_token = control["access_token"].as<std::string>();

    // web_gateway
    const YAML::Node& gateway = root_["web_gateway"];
    web_gateway.web_dir_path  = getPath(gateway["web_dir_path"].as<std::string>());
    web_gateway.bind_address  = gateway["bind_address"].as<std::string>();
    web_gateway.port          = gateway["port"].as<int>();
    web_gateway.access_token  = gateway["access_token"].as<std::string>();

    // local control
    const YAML::Node& get_local = root_["local_control"];
    local_control.bind_address = get_local["bind_address"].as<std::string>();
    local_control.port         = get_local["port"].as<int>();
    local_control.access_token = get_local["access_token"].as<std::string>();

    // sub mocap
    const YAML::Node& get_sub_mocap = root_["sub_mocap"];
    sub_mocap.bind_address = get_sub_mocap["bind_address"].as<std::string>();
    sub_mocap.port         = get_sub_mocap["port"].as<int>();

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
    target_robot_state              = root_["target_robot_state"].as<std::string>();
    mocap_ue5_msg_version           = root_["mocap_ue5_msg_version"].as<std::string>();

    // topic related
    personal_topic_suffix           = root_["personal_topic_suffix"].as<std::string>();
    auto withSuffix = [&](const std::string& key) -> std::string {
        return add_topic_suffix(root_[key].as<std::string>(), personal_topic_suffix);
    };
    lowcmd_topic                    = withSuffix("lowcmd_topic");
    lowstate_topic                  = withSuffix("lowstate_topic");
    robot_lowcmd_topic              = withSuffix("robot_lowcmd_topic");
    robot_lowstate_topic            = withSuffix("robot_lowstate_topic");
    mujoco_lowcmd_topic             = withSuffix("mujoco_lowcmd_topic");
    mujoco_lowstate_topic           = withSuffix("mujoco_lowstate_topic");
    bridge_lowcmd_topic             = withSuffix("bridge_lowcmd_topic");
    bridge_lowstate_topic           = withSuffix("bridge_lowstate_topic");
    mocap_ue5_topic                 = withSuffix("mocap_ue5_topic");
    mocap_local_topic               = withSuffix("mocap_local_topic");
    mocap_ue5_response_topic        = withSuffix("mocap_ue5_response_topic");
    mocap_ue5_cmd_topic             = withSuffix("mocap_ue5_cmd_topic");
    robot_ue5_topic                 = withSuffix("robot_ue5_topic");
    mujoco_keypoints_topic          = withSuffix("mujoco_keypoints_topic");
    mocap_ue5_hands_topic           = withSuffix("mocap_ue5_hands_topic");
    hands_state_topic               = withSuffix("hands_state_topic");
    hands_cmd_topic                 = withSuffix("hands_cmd_topic");
    mocap_ue5_head_gimbal_topic     = withSuffix("mocap_ue5_head_gimbal_topic");

    // collection related
    enable_collection_pub           = root_["enable_collection_pub"].as<bool>();
    collection_body_frame_topic     = withSuffix("collection_body_frame_topic");
    collection_hands_frame_topic    = withSuffix("collection_hands_frame_topic");

    // webctrl related
    mocap_ue5_web_topic             = withSuffix("mocap_ue5_web_topic");
    mocap_ue5_web_response_topic    = withSuffix("mocap_ue5_web_response_topic");
    mocap_ue5_hands_web_topic       = withSuffix("mocap_ue5_hands_web_topic");
    mocap_ue5_head_gimbal_web_topic = withSuffix("mocap_ue5_head_gimbal_web_topic");
    hands_state_web_topic           = withSuffix("hands_state_web_topic");
    hands_cmd_web_topic             = withSuffix("hands_cmd_web_topic");
    web_cmds_topic                  = withSuffix("web_cmds_topic");
    web_cmds_response_topic         = withSuffix("web_cmds_response_topic");
    spec_cmds_topic                 = withSuffix("spec_cmds_topic");
    spec_cmds_response_topic        = withSuffix("spec_cmds_response_topic");
    model_switch_topic              = withSuffix("model_switch_topic");
    model_switch_response_topic     = withSuffix("model_switch_response_topic");
    model_list_topic                = withSuffix("model_list_topic");
    model_list_response_topic       = withSuffix("model_list_response_topic");
    fault_code_topic                = withSuffix("fault_code_topic");
    inference_topic                 = withSuffix("inference_topic");
    log_gae_topic                   = withSuffix("log_gae_topic");
    model_heart_topic               = withSuffix("model_heart_topic");
    GAE_status_topic                = withSuffix("GAE_status_topic");
    robot_ue5_web_topic             = withSuffix("robot_ue5_web_topic");
    body_pose_topic                 = withSuffix("body_pose_topic");

    actor_joint_names               = root_["actor_joint_names"].as<std::vector<std::string>>();
    env_joint_names                 = root_["env_joint_names"].as<std::vector<std::string>>();
    valid_gamepad_type              = root_["valid_gamepad_type"].as<std::vector<std::string>>();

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
        hand_map[name]         = loadHandConfigFromNode(node, name);
    }
    normalize_hands_input      = root_["normalize_hands_input"].as<bool>();
    hands_order_reversed       = root_["hands_order_reversed"].as<bool>();
    
    // get robots config
    const YAML::Node& robots_node = root_["robots"];
    for (const auto& it : robots_node) {
        const std::string name = it.first.as<std::string>();
        const auto& node       = it.second;
        robot_map[name]        = loadRobotConfigFromNode(node, name);
    }

    // get gimbals config
    const YAML::Node& gimbals_node = root_["gimbals"];
    for (const auto& it : gimbals_node) {
        const std::string name = it.first.as<std::string>();
        const auto& node       = it.second;
        gimbal_map[name]       = loadGimbalConfigFromNode(node, name);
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
    enable_log        = root_["enable_log"].as<bool>();
    enable_print_log  = root_["enable_print_log"].as<bool>();
    log_name          = root_["log_name"].as<std::string>();
    log_path          = std::string("");

    enable_sim2real_keyboard_control = root_["enable_sim2real_keyboard_control"].as<bool>();
    enable_mocap_cmd_control         = root_["enable_mocap_cmd_control"].as<bool>();
    enable_robot_ue5_control         = root_["enable_robot_ue5_control"].as<bool>();
    enable_head_gimbal_control       = root_["enable_head_gimbal_control"].as<bool>();
    enable_zero_torque_state         = root_["enable_zero_torque_state"].as<bool>();
    enable_move_to_default_pose      = root_["enable_move_to_default_pose"].as<bool>();
    enable_auto_enter_policy         = root_["enable_auto_enter_policy"].as<bool>();
    enable_keep_init_dof_pos         = root_["enable_keep_init_dof_pos"].as<bool>();
    enable_shutdown_motion_service   = root_["enable_shutdown_motion_service"].as<bool>();
    enable_warmup_imitate_self_mocap = root_["enable_warmup_imitate_self_mocap"].as<bool>();
}

