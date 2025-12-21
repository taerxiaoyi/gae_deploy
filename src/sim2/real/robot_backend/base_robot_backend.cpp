// ===== src/sim2/real/robot_backend/base_robot_backend.cpp =====
#include "sim2/real/robot_backend/base_robot_backend.h"

BaseRobotBackend::BaseRobotBackend(std::shared_ptr<const BaseRobotConfig> cfg,
                                   const std::string& net_interface,
                                   const std::string& hands_type)
: cfg_(cfg),
  net_interface_(net_interface),
  hands_type_(hands_type),
  control_dt_(cfg->getPolicyDt()),
  jointDim_(cfg->num_actions),
  handsDim_(cfg->hand_map.at(hands_type).hands_num)
{
  
}

void BaseRobotBackend::initChannel()
{
  initKeypointsPublisher();
  initCmdsResponsePublisher();
}

void BaseRobotBackend::initKeypointsPublisher() 
{
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
  keypoints_publisher_ = std::make_unique<custom::ChannelPublisher<mujoco_visualization_KeypointsMsg>>(cfg_->mujoco_keypoints_topic, &mujoco_visualization_KeypointsMsg_desc);
  keypoints_publisher_->InitChannel();
}

void BaseRobotBackend::initCmdsResponsePublisher() 
{
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
  cmds_response_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>>("WR/CmdsResponse", &WR_GAE_WebCmds_Msg_desc);
  cmds_response_publisher_->InitChannel();
}

void BaseRobotBackend::publishKeypoints(const Eigen::VectorXf& keypoints) 
{
  if (!keypoints_publisher_) return;
  if (keypoints.size() != 90) return;
  Eigen::Map<Eigen::VectorXf>(keypoints_msg_.keypoints, 90) = keypoints;
  keypoints_publisher_->Write(keypoints_msg_);
}

void BaseRobotBackend::publishCmdsResponse(const WR_GAE_WebCmds_Type& cmds) 
{
  if (!cmds_response_publisher_) return;
  cmds_response_msg_.cmds = cmds;
  cmds_response_msg_.timestamp = static_cast<int32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
  cmds_response_publisher_->Write(cmds_response_msg_); 
}

bool BaseRobotBackend::checkTimeout(int64_t last_ns, std::chrono::milliseconds timeout)
{
  const int64_t now_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count();

  return (now_ns - last_ns) < std::chrono::duration_cast<std::chrono::nanoseconds>(timeout).count();
}
