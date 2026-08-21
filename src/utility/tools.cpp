#include "utility/tools.h"

namespace tools {
    std::shared_ptr<BaseRobotConfig> loadConfig(const std::string& config_name) {
        const std::string config_path = getPath("config/" + config_name + ".yaml");
        if(!std::filesystem::exists(config_path)){
            FRC_ERROR("[loadConfig] predefine:config_file_not_found" << config_path);
            throw std::runtime_error("[loadConfig] Config file not found: " + config_path);
        }
        return std::make_shared<EmanRobotConfig>(config_path);
    }

    Eigen::VectorXf pd_control(const Eigen::VectorXf& target_q,
                                  const Eigen::VectorXf& q,
                                  const Eigen::VectorXf& kp,
                                  const Eigen::VectorXf& target_dq,
                                  const Eigen::VectorXf& dq,
                                  const Eigen::VectorXf& kd) {
    return (target_q - q).cwiseProduct(kp) + (target_dq - dq).cwiseProduct(kd);
    }
    
#ifdef USE_MUJOCO
    void checkMujucoVersion(){
        if (mjVERSION_HEADER != mj_version()) { 
            FRC_ERROR("[checkMujucoVersion] Headers and library have different versions!");
            throw std::runtime_error("Headers and library have different versions!");
        }
        FRC_INFO("[checkMujucoVersion] MuJoCo version: "<< mj_versionString());
    }
#endif

#ifdef USE_TORCH
    torch::Device getDefaultDevice(const std::string& device) {
        if (device == "cuda") {       
            #if defined(__APPLE__)
                FRC_INFO("[getDefaultDevice] Running on macOS. Using CPU.");
                return torch::kCPU;
            #elif defined(_WIN32) || defined(__linux__)
                if (torch::cuda::is_available()) {
                    FRC_INFO("[getDefaultDevice] CUDA available. Using GPU.");
                    return torch::kCUDA;
                } else {
                    FRC_INFO("[getDefaultDevice] CUDA not available. Using CPU.");
                    return torch::kCPU;
                }
            #else
                FRC_WARN("[getDefaultDevice] Unknown platform. Defaulting to CPU.");
                return torch::kCPU;
            #endif
        }else {
            return torch::kCPU;
        }
    }

    torch::Dtype parseDtype(const std::string& precision){
        if(precision == "fp32") return torch::kFloat32;
        if(precision == "fp16") return torch::kFloat16;
        if(precision == "int8") return torch::kInt8;
        throw std::invalid_argument("Unknown dtype string: " + precision);
    }
#endif

#ifdef USE_OPENVINO
    std::vector<std::string> getOpenVINODevices() {
        std::vector<std::string> devices_lower;
        try {       
            ov::Core core;
            auto devices = core.get_available_devices();

            for (auto& d : devices){
                std::string dev = d;
                std::transform(dev.begin(), dev.end(), dev.begin(), ::tolower);
                devices_lower.push_back(dev);
            }
        } catch (const std::exception& e) {
            FRC_ERROR("[getOpenVINODevices] Failed to get OpenVINO devices: " << e.what());
        }
        return devices_lower;
    }
#endif  

    Eigen::Vector3f get_gravity_orientation(const Eigen::Vector4f& q) {
        float qw = q[0], qx = q[1], qy = q[2], qz = q[3];

        Eigen::Vector3f g;
        g[0] = 2 * (-qz * qx + qw * qy);
        g[1] = -2 * (qz * qy + qw * qx);
        g[2] = 1 - 2 * (qw * qw + qz * qz);
        return g;
    }

    Eigen::Vector3f quat_rotate_inverse_on_gravity(const Eigen::Vector4f& q) {
        Eigen::Vector3f v(0.0f, 0.0f, -1.0f);  // world gravity vector

        float qw = q[0];
        Eigen::Vector3f q_vec = q.tail<3>();

        Eigen::Vector3f a = v * (2.0f * qw * qw - 1.0f);
        Eigen::Vector3f b = 2.0f * qw * q_vec.cross(v);
        Eigen::Vector3f c = 2.0f * q_vec * (q_vec.dot(v));

        return a - b + c;
    }

    // 输入四元数格式：[w, x, y, z]
    // float getHeadingFromQuat(const Eigen::Vector4f& quat) {
    //     Eigen::Vector3f vec(1.0f, 0.0f, 0.0f);  // 初始方向向量 (x-axis)
    //     float w = quat[0];
    //     Eigen::Vector3f xyz = quat.tail<3>();  // 提取 x, y, z

    //     Eigen::Vector3f t = 2.0f * xyz.cross(vec);
    //     Eigen::Vector3f forward = vec + w * t + xyz.cross(t);

    //     float heading = std::atan2(forward[1], forward[0]);  // atan2(y, x)
    //     return heading;
    // }

    float getHeadingFromQuat(const Eigen::Vector4f& quat, bool is_warm_up) {
        static float heading_offset = 0.0f;

        Eigen::Vector3f vec(1.0f, 0.0f, 0.0f);
        float w = quat[0];
        Eigen::Vector3f xyz = quat.tail<3>();

        Eigen::Vector3f t = 2.0f * xyz.cross(vec);
        Eigen::Vector3f forward = vec + w * t + xyz.cross(t);

        float heading = std::atan2(forward.y(), forward.x());

        if (is_warm_up) heading_offset = heading;

        float relative_heading = heading - heading_offset;

        // ---- 手动 wrap 到 [-pi, pi] ----
        if (relative_heading > M_PI) relative_heading -= 2.0f * M_PI;
        if (relative_heading < -M_PI) relative_heading += 2.0f * M_PI;

        return relative_heading;
    }

    Eigen::MatrixXf compute_teleop_observation(const Eigen::MatrixXf& motion_body_pos,  // [T, 90]
                                               const Eigen::VectorXf& damping,          // [T-1]
                                               float dt) 
    {
        int T = motion_body_pos.rows();      // 时间步数
        int D = motion_body_pos.cols();      // 90
        int J = D / 3;                       // 30

        // 输出
        Eigen::MatrixXf local_motion = Eigen::MatrixXf::Zero(T, D);

        // 1. 计算 root 起始位置（第0帧，第0个关键点的3D坐标）
        Eigen::Vector3f ref_root_start = motion_body_pos.block(0, 0, 1, 3).transpose();  // [3]

        // 2. 所有位置减去 ref_root_start，实现相对坐标系（只对 pos[t][j]）
        for (int t = 0; t < T; ++t) {
            for (int j = 0; j < J; ++j) {
                for (int d = 0; d < 3; ++d) {
                    local_motion(t, j * 3 + d) = motion_body_pos(t, j * 3 + d) - ref_root_start(d);
                }
            }
        }

        // 3. 第1帧到最后一帧：计算速度并除以dt * 5
        for (int t = 1; t < T; ++t) {
            for (int j = 0; j < J; ++j) {
                for (int d = 0; d < 3; ++d) {
                    float vel = (motion_body_pos(t, j * 3 + d) - motion_body_pos(0, j * 3 + d)) / dt / 5.f;
                    local_motion(t, j * 3 + d) = vel;
                }
            }
        }

        // 4. 对于第1帧及以后，将 XY 平面除以 damping（不对 Z 做处理）
        for (int t = 1; t < T; ++t) {
            float damp = damping(t - 1);
            for (int j = 0; j < J; ++j) {
                local_motion(t, j * 3 + 0) /= damp;  // x
                local_motion(t, j * 3 + 1) /= damp;  // y
            }
        }

        // 5. 把第0帧的 root（第0个点）替换为第1帧的 root
        local_motion.row(0).segment(0, 3) = local_motion.row(1).segment(0, 3);

        return local_motion;  // shape: [T, 90]
    }

    Eigen::VectorXf resolveCompatibilityConcat(const Eigen::VectorXf& state, const Eigen::VectorXi& joint_concat_index){
        Eigen::VectorXf result(joint_concat_index.size());
        for (int i = 0; i < joint_concat_index.size(); ++i) {
            result(i) = state(joint_concat_index(i));
        }
        return result;
    }

    std::pair<Eigen::VectorXf, Eigen::VectorXf> resolveCompatibilitySplit(const Eigen::VectorXf& state, 
                                                                          const std::unordered_map<std::string, Eigen::VectorXi>& joint_split_index)
    {
        const auto& skeleton_index = joint_split_index.at("skeleton");
        const auto& hands_index    = joint_split_index.at("hands");

        Eigen::VectorXf skeleton(skeleton_index.size());
        Eigen::VectorXf hands(hands_index.size());

        for (int i = 0; i < skeleton_index.size(); ++i) {
            skeleton(i) = state(skeleton_index(i));
        }

        for (int i = 0; i < hands_index.size(); ++i) {
            hands(i) = state(hands_index(i));
        }

        return {skeleton, hands};
    }

    Eigen::VectorXf concatJointAndHand(const Eigen::VectorXf& joint,
                                       const Eigen::VectorXf& hands,
                                       int jointDim,
                                       int handsDim) {
        Eigen::VectorXf result(jointDim + handsDim);
        result.segment(0, jointDim) = joint;

        if (handsDim > 0 && hands.size() == handsDim) {
            result.segment(jointDim, handsDim) = hands;
        } 
        return result;
    }

    std::string formatRegisters(const std::vector<std::pair<std::string, char>>& regs) {
        std::ostringstream oss;
        oss << "[";
        for (size_t i = 0; i < regs.size(); ++i) {
            oss << "(\"" << regs[i].first << "\", " << regs[i].second << ")";
            if (i + 1 < regs.size()) oss << ", ";
        }
        oss << "]";
        return oss.str();
    }

    std::string now_str() {
        using namespace std::chrono;
        auto now = system_clock::now();
        auto us = duration_cast<microseconds>(now.time_since_epoch()) % 1000000;
        std::time_t tt = system_clock::to_time_t(now);
        std::tm tm{};
        localtime_r(&tt, &tm);
        std::ostringstream oss;
        oss << std::setfill('0')
            << std::setw(2) << tm.tm_mday << "_"
            << std::setw(2) << tm.tm_hour << "-"
            << std::setw(2) << tm.tm_min << "-"
            << std::setw(2) << tm.tm_sec << "."
            << std::setw(2) << (us.count()/10000);
        return oss.str();
    }

    float clip(float value, float low_bound, float high_bound){
        return std::clamp(value, low_bound, high_bound);
    }

    float map01ToJoint(float value, float low_bound, float high_bound, bool reversed){
        if (reversed) value = 1.0f - value;
        return low_bound + value * (high_bound - low_bound);
    }

    void printCurrentVersion(){
        FRC_INFO("[printCurrentVersion] Current Policy Deploy Version: " << POLICY_DEPLOY_VERSION_STR);
    }

    void addCommonRobotOptions(cxxopts::Options& options) {
        options.add_options("common")
            ("c,config", "Config name (e.g., g1_eman)", cxxopts::value<std::string>())
            ("hands_type", "Hands type: box | dex3 | wuji | inspire_dfx | brainco_revo2", cxxopts::value<std::string>()->default_value("box"))
            ("mocap_msg_version", "Type name: v1 | v2", cxxopts::value<std::string>()->default_value(""))
            ("topic_name", "Topic name: mujoco | bridge | rt", cxxopts::value<std::string>()->default_value("mujoco"))
            ("l,lang", "Language Support: en | zh", cxxopts::value<std::string>()->default_value("en"))
            ("n,net", "Network interface name for sim2real", cxxopts::value<std::string>()->default_value("eth0"))
            ("hands_order_reversed", "Hand order reversed (default hands order first left and then right)", cxxopts::value<bool>()->default_value("false"))
            ("webctrl", "Run in web control mode", cxxopts::value<bool>()->default_value("false"))
            ("v,version", "Show version information")
            ("h,help", "Print usage");
    }

    bool handleCommonCliFlow(const cxxopts::ParseResult& result, cxxopts::Options& options){
        if (result.count("version")) {
            tools::printCurrentVersion();
            return true;
        }

        if (result.count("help") || !result.count("config")) {
            FRC_INFO("[handleCommonCliFlow] \n" << options.help());
            return true;
        }

        tools::printCurrentVersion();
        return false;
    }

    std::string createLogFolder(const std::string& parent_folder, const std::string& log_name){
        std::string base_ = getPath(parent_folder);
        // timestamp folder: YYYYMM_HHMM
        auto now = std::chrono::system_clock::now();
        std::time_t tt = std::chrono::system_clock::to_time_t(now);
        std::tm tm{};
        localtime_r(&tt, &tm);
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d", tm.tm_year+1900, tm.tm_mon+1, tm.tm_mday, tm.tm_hour, tm.tm_min);
        std::string session_dir_ = base_ + "/" + buf;
        if (!log_name.empty()) session_dir_ += std::string("_") + log_name;
        std::filesystem::create_directories(session_dir_);
        return session_dir_;
    }
    
    void changeToWebCtrlModeTopic(std::shared_ptr<BaseRobotConfig> config) {
        config->enable_webctrl              = true;
        config->mocap_ue5_topic             = config->mocap_ue5_web_topic;
        config->mocap_ue5_response_topic    = config->mocap_ue5_web_response_topic;
        config->mocap_ue5_hands_topic       = config->mocap_ue5_hands_web_topic;
        config->mocap_ue5_head_gimbal_topic = config->mocap_ue5_head_gimbal_web_topic;
        config->hands_state_topic           = config->hands_state_web_topic;
        config->hands_cmd_topic             = config->hands_cmd_web_topic;
        config->robot_ue5_topic             = config->robot_ue5_web_topic;
    }

    void changeLowLevelTopicByTopicType(const std::shared_ptr<BaseRobotConfig>& config, const std::string& topic_name) {
        if (!config) {
            throw std::runtime_error("[changeLowLevelTopicByTopicType] config is nullptr");
        }

        // change topic name according to topic name type
        if (topic_name == "rt") {
            config->lowcmd_topic   = config->unitree_lowcmd_topic;
            config->lowstate_topic = config->unitree_lowstate_topic;
        } else if (topic_name == "bridge") {
            config->lowcmd_topic   = config->bridge_lowcmd_topic;
            config->lowstate_topic = config->bridge_lowstate_topic;
        } else {
            config->lowcmd_topic   = config->mujoco_lowcmd_topic;
            config->lowstate_topic = config->mujoco_lowstate_topic;
        }
    }

    void adjustConfigByOpts(const std::shared_ptr<BaseRobotConfig>& config, ProgramOptions& opts) {
        changeLowLevelTopicByTopicType(config, opts.topic_name);
        if (opts.enable_webctrl) changeToWebCtrlModeTopic(config); // resolve webctrl topic

        // log related
        if (!opts.log_name.empty()) config->log_name = opts.log_name;
        if (opts.enable_log) config->enable_log = opts.enable_log;

        // hands related
        if (!opts.hands_type.empty()) config->hands_type = opts.hands_type;
        if (opts.hands_order_reversed) config->hands_order_reversed = opts.hands_order_reversed;
        config->checkHandTypeValidity(config->hands_type);

        // zero torque related
        if (opts.enable_zero_torque) config->enable_zero_torque_state = opts.enable_zero_torque;

        if (opts.no_default_pose) {
            config->enable_zero_torque_state = false;
            config->enable_move_to_default_pose = false;
        }

        // gimbal related
        if (opts.enable_gimbal) config->enable_head_gimbal_control = opts.enable_gimbal;

        // robot ue control
        if (opts.enable_robot_ue5_control) {
            config->enable_robot_ue5_control = opts.enable_robot_ue5_control;
            DBG_INFO("[adjustConfigByOpts] enable robot ue5 control");
        }

        // mocap msg type
        if (!opts.mocap_msg_version.empty()) config->mocap_ue5_msg_version = opts.mocap_msg_version;
        // set language
        setLogLanguage(opts.lang);

        // record terminal opts
        config->terminal_config = opts;

        // http control
        if (opts.enable_http_control) config->enable_http_control = opts.enable_http_control;
    }

    std::string getExecFileName(char** argv) {
        return std::filesystem::path(argv[0]).filename().string();
    }

    void setLogLanguage(std::string language) {
        GlobalSettings::setLanguage(GlobalSettings::parseLanguage(language));
    }

    bool getCommonOpts(ProgramOptions& opts, const cxxopts::ParseResult& result) {
        opts.config_name          = result["config"].as<std::string>();
        opts.hands_type           = result["hands_type"].as<std::string>();
        opts.mocap_msg_version    = result["mocap_msg_version"].as<std::string>();
        opts.topic_name           = result["topic_name"].as<std::string>();
        opts.lang                 = result["lang"].as<std::string>();
        opts.net                  = result["net"].as<std::string>();
        opts.hands_order_reversed = result["hands_order_reversed"].as<bool>();
        opts.enable_webctrl       = result["webctrl"].as<bool>();
        
        // lowercase string args
        cli::to_lower(opts.hands_type);
        cli::to_lower(opts.topic_name);
        cli::to_lower(opts.lang);

        if(!cli::validate_option("hands_type", opts.hands_type, {"box", "dex3", "wuji", "inspire_dfx", "brainco_revo2"})) return false;
        if(!cli::validate_option("mocap_msg_version", opts.mocap_msg_version, {"", "v1", "v2"})) return false;
        if(!cli::validate_option("topic_name", opts.topic_name, {"mujoco", "bridge", "rt"})) return false;
        if(!cli::validate_option("lang", opts.lang, {"en", "zh"})) return false;
        
        return true;
    }

    void setJsonResponse(httplib::Response& response, int status, const std::string& body) {
        response.status = status;
        response.set_content(body, "application/json; charset=utf-8");
        response.set_header("Cache-Control", "no-store");
        response.set_header("X-Content-Type-Options", "nosniff");
    }
}
