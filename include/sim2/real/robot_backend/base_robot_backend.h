#pragma once
#include <thread>
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/Keypoints.h" 
#include "state_machine/StateMachine.h"

#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

class BaseRobotBackend {
public:
  BaseRobotBackend(std::shared_ptr<const BaseRobotConfig> cfg, const std::string& net_interface);
  virtual ~BaseRobotBackend();
  virtual void initChannel();
  virtual void initHgLowstateChannels() = 0;
  void initKeypointsPublisher();
  void publishKeypoints(const Eigen::VectorXf& keypoints);

  virtual bool isConnected() const;
  virtual void waitForLowState();
  virtual void updateLastMsgTime();
  static bool checkTimeout(int64_t last_ns, std::chrono::milliseconds timeout);
  virtual bool getRawState(CustomTypes::RobotBackendRawState& out);
  virtual void setUserInputPtr(std::shared_ptr<Listener> listener);
  virtual void sendAction(const CustomTypes::RobotBackendAction& action) = 0;
  virtual void sendHandCmd(const CustomTypes::RobotBackendHands& hands) = 0;
  
  // for simulate robot
  virtual void initSimulateChannel() {};
  virtual bool getRawAction(CustomTypes::RobotBackendAction& out);
  virtual void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) = 0;
  virtual void printJoystickStatus();

  // for hands 
  virtual void initHandsChannel() = 0;
  virtual bool getRawHandState(CustomTypes::RobotBackendRawHandState& out);
  virtual void getAllHandLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const = 0;
  virtual void stopHandsMotors() {};

protected:
  float control_dt_;
  int jointDim_, handsDim_;
  std::string net_interface_;
  std::shared_ptr<StateMachine> state_machine_ = nullptr;
  std::shared_ptr<const BaseRobotConfig> cfg_;
  std::shared_ptr<Listener> listenerPtr_;

  std::atomic<int64_t> last_msg_time_ns_{0};                       // last time for receiving lowstate data
  DataBuffer<CustomTypes::RobotBackendRawState> raw_state_buffer_; // interface with sim2real env
  DataBuffer<CustomTypes::RobotBackendAction> raw_action_buffer_;  // interface with simulate robot
  DataBuffer<CustomTypes::RobotBackendRawHandState> raw_hands_state_buffer_;  // interface with hands related
  
  // visualization 
  mujoco_visualization_KeypointsMsg keypoints_msg_;
  std::unique_ptr<custom::ChannelPublisher<mujoco_visualization_KeypointsMsg>> keypoints_publisher_; 
  
  CustomTypes::RobotBackendRawHandState raw_hand_state_;
};

