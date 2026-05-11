#pragma once
#include <thread>
#include "sim2/base_hands_attribute.h"
#include "state_machine/StateMachine.h"
#include "tasks/utils/mocap/Keypoints.h" 
#include "tasks/utils/mocap/MocapUEHandData.h" 
#include "sim2/real/hands_backend/base_hands_backend.h"

#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

class BaseRobotBackend : public BaseHandsAttribute{
public:
  BaseRobotBackend(std::shared_ptr<const BaseRobotConfig> cfg, const std::string& net_interface);
  virtual ~BaseRobotBackend();
  void checkMsgType();
  void initRobotIO();
  virtual void shutdownMotionService() {};
  virtual void initHgChannels() = 0;
  
  void parseHandsCMD(const CustomTypes::RobotBackendHands& hands);
  virtual void initChannel() = 0;
  virtual void initHgLowstateChannels() = 0;

  // keypoints visualization related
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
  void initHandsCMDChannel();
  virtual void initDex3HandsCMDChannel() {};
  virtual void initSpireHandsCMDChannel() {};
  virtual void initWujiHandsCMDChannel() {};
  virtual void initRevo2HandsCMDChannel() {};
  void initHandStateChannel();
  virtual void initDex3HandStateChannel() {};
  virtual void initInspireHandStateChannel() {};
  virtual void initWujiStateChannel() {};
  virtual void initRevo2StateChannel() {};
  virtual bool getRawHandState(CustomTypes::RobotBackendRawHandState& out);
  virtual void stopHandsMotors() {};

  void initHandsStatePublisher();
  void publishHandsState();
  
protected:
  // hands related
  Eigen::VectorXf left_hand_pos_, right_hand_pos_;
  Eigen::VectorXf left_hand_vel_, right_hand_vel_;
  Eigen::VectorXf left_hand_pGain_, right_hand_pGain_;
  Eigen::VectorXf left_hand_dGain_, right_hand_dGain_;

  float control_dt_;
  int jointDim_;
  std::string net_interface_;
  std::shared_ptr<StateMachine> state_machine_ = nullptr;
  std::shared_ptr<Listener> listenerPtr_;

  std::atomic<int64_t> last_msg_time_ns_{0};                       // last time for receiving lowstate data
  DataBuffer<CustomTypes::RobotBackendRawState> raw_state_buffer_; // interface with sim2real env
  DataBuffer<CustomTypes::RobotBackendAction> raw_action_buffer_;  // interface with simulate robot
  DataBuffer<CustomTypes::RobotBackendRawHandState> raw_hands_state_buffer_;  // interface with hands related
  
  // keypoints visualization related
  mujoco_visualization_KeypointsMsg keypoints_msg_;
  std::unique_ptr<custom::ChannelPublisher<mujoco_visualization_KeypointsMsg>> keypoints_publisher_; 
  
  CustomTypes::RobotBackendRawHandState raw_hand_state_;
  std::unique_ptr<BaseHandsBackend> hands_backend_;

  MocapUEHandData_Msg hands_state_msg_{0};
  std::unique_ptr<custom::ChannelPublisher<MocapUEHandData_Msg>> hands_state_publisher_; 
};

