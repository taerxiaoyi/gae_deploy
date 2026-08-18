// utility/tools.h
#pragma once

#include <cmath>
#include <memory>
#include <httplib.h>
#include <stdexcept>
#include <filesystem>
#include <Eigen/Dense>
#ifdef USE_TORCH
#include <torch/torch.h>
#endif
#ifdef USE_OPENVINO
#include <openvino/openvino.hpp>
#endif
#ifdef USE_MUJOCO
#include <mujoco/mujoco.h>
#endif
#include "utility/cli.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/EmanRobotConfig.h"
#include "utility/program_options.h"
#include "config/UnitreeRobotConfig.h"
#include "utility/project_path_resolver.h"

namespace tools {
    std::shared_ptr<BaseRobotConfig> loadConfig(const std::string& config_name);
    Eigen::VectorXf pd_control(const Eigen::VectorXf& target_q,
                               const Eigen::VectorXf& q,
                               const Eigen::VectorXf& kp,
                               const Eigen::VectorXf& target_dq,
                               const Eigen::VectorXf& dq,
                               const Eigen::VectorXf& kd);
#ifdef USE_MUJOCO
    void checkMujucoVersion();
#endif
#ifdef USE_TORCH
    torch::Device getDefaultDevice(const std::string& device); 
    torch::Dtype parseDtype(const std::string& precision);
#endif
#ifdef USE_OPENVINO
    std::vector<std::string> getOpenVINODevices();
#endif
    Eigen::Vector3f get_gravity_orientation(const Eigen::Vector4f& q);
    Eigen::Vector3f quat_rotate_inverse_on_gravity(const Eigen::Vector4f& q);
    float getHeadingFromQuat(const Eigen::Vector4f& quat, bool is_warm_up);
    
    Eigen::MatrixXf compute_teleop_observation(const Eigen::MatrixXf& motion_body_pos,  // [T, 90]
                                               const Eigen::VectorXf& damping,          // [T-1]
                                               float dt);                                      
    Eigen::VectorXf resolveCompatibilityConcat(const Eigen::VectorXf& state, const Eigen::VectorXi& joint_concat_index);
    std::pair<Eigen::VectorXf, Eigen::VectorXf> resolveCompatibilitySplit(const Eigen::VectorXf& state, 
                                                                          const std::unordered_map<std::string, Eigen::VectorXi>& joint_split_index); 
    Eigen::VectorXf concatJointAndHand(const Eigen::VectorXf& joint,
                                       const Eigen::VectorXf& hands,
                                       int jointDim,
                                       int handsDim);

    std::string formatRegisters(const std::vector<std::pair<std::string, char>>& regs);

    std::string now_str();
    float clip(float value, float low_bound, float high_bound);
    float map01ToJoint(float value, float low_bound, float high_bound, bool reversed);
    void printCurrentVersion();
    void addCommonRobotOptions(cxxopts::Options& options);
    bool handleCommonCliFlow(const cxxopts::ParseResult& result, cxxopts::Options& options);
    std::string createLogFolder(const std::string& parent_folder = std::string("log"), const std::string& log_name = std::string());
    void changeToWebCtrlModeTopic(std::shared_ptr<BaseRobotConfig> config);
    void changeLowLevelTopicByTopicType(const std::shared_ptr<BaseRobotConfig>& config, const std::string& topic_name);
    void adjustConfigByOpts(const std::shared_ptr<BaseRobotConfig>& config, ProgramOptions& opts);
    std::string getExecFileName(char** argv);
    void setLogLanguage(std::string language = "en");
    bool getCommonOpts(ProgramOptions& opts, const cxxopts::ParseResult& result);
    void setJsonResponse(httplib::Response& response, int status, const std::string& body);
}
