#pragma once
#include <thread>
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/Keypoints.h" 
#include "tasks/utils/mocap/WebCmdsMsg.h"
#include "state_machine/StateMachine.h"

#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

class BaseRobotBackend {
public:
  BaseRobotBackend(std::shared_ptr<const BaseRobotConfig> cfg,
                   const std::string& net_interface,
                   const std::string& hands_type);
  virtual ~BaseRobotBackend() {
    if (listenerPtr_) {
        listenerPtr_->stop();
        listenerPtr_->join();
    }
  }
  virtual void initChannel();
  virtual void initHgLowstateChannels() = 0;
  void initKeypointsPublisher();
  void initCmdsResponsePublisher();
  void publishKeypoints(const Eigen::VectorXf& keypoints);
  void publishCmdsResponse(const WR_GAE_WebCmds_Type& cmds);

  virtual bool isConnected() const = 0;
  virtual void waitForLowState() = 0;
  static bool checkTimeout(int64_t last_ns, std::chrono::milliseconds timeout);
  virtual bool getRawState(CustomTypes::RobotBackendRawState& out) = 0;
  virtual void setUserInputPtr(std::shared_ptr<Listener> listener) {listenerPtr_ = listener;}
  virtual void sendAction(const CustomTypes::RobotBackendAction& action) = 0;
  
  // for simulate robot
  virtual void initSimulateChannel() {};
  virtual bool getRawAction(CustomTypes::RobotBackendAction& out) = 0;
  virtual void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) = 0;

protected:
  float control_dt_;
  int jointDim_, handsDim_;
  std::shared_ptr<StateMachine> state_machine_ = nullptr;
  std::shared_ptr<const BaseRobotConfig> cfg_;
  std::shared_ptr<Listener> listenerPtr_;

  std::string net_interface_;
  std::string hands_type_;
  
  // visualization 
  mujoco_visualization_KeypointsMsg keypoints_msg_;
  std::unique_ptr<custom::ChannelPublisher<mujoco_visualization_KeypointsMsg>> keypoints_publisher_; 

  mutable WR_GAE_WebCmds_Msg cmds_response_msg_;
  std::unique_ptr<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>> cmds_response_publisher_; 
};

