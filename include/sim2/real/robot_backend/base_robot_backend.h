#pragma once
#include <thread>
#include "runtime/runtime_status.h"
#include "sim2/base_hands_attribute.h"
#include "state_machine/StateMachine.h"
#include "tasks/utils/mocap/Keypoints.h" 

#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

class BaseRobotBackend : public BaseHandsAttribute{
public:
  BaseRobotBackend(std::shared_ptr<const BaseRobotConfig> cfg, const std::string& net_interface);
  virtual ~BaseRobotBackend();
  void checkMsgType();
  virtual void shutdownMotionService() { 
    RuntimeStatus::instance().setPhase(RuntimePhase::SwitchingDebugMode); 
    RuntimeStatus::instance().setRobotState(static_cast<int>(7), "debug_mode");
  };
  virtual void initHgChannels() = 0;
  
  virtual void initChannel() = 0;
  virtual void initHgLowstateChannels() = 0;

  // keypoints visualization related
  void initKeypointsPublisher();
  void publishKeypoints(const Eigen::VectorXf& keypoints);
  
  // Mocap used msg related
  void initMocapUsedMsgPublisher();
  void publishMocapUsedMsg(const MocapUE_Msg& mocpaue_msg);

  virtual bool isConnected() const;
  virtual bool isPolicyAlive() const;
  virtual void waitForLowState();
  virtual void updateLastMsgTime();
  virtual void updateLastCmdTime();
  static bool checkTimeout(int64_t last_ns, std::chrono::milliseconds timeout);
  virtual bool getRawState(CustomTypes::RobotBackendRawState& out);
  virtual void setUserInputPtr(std::shared_ptr<Listener> listener);
  virtual void sendAction(const CustomTypes::RobotBackendAction& action) = 0;
  
  // for simulate robot
  virtual void initSimulateChannel() {};
  virtual bool getRawAction(CustomTypes::RobotBackendAction& out);
  virtual void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) = 0;

  virtual void printRobotStatus();
  virtual void printJoystickStatus();

  // for gae model switch
  virtual bool isGAEMode() { return true; };
  
protected:
  float control_dt_;
  int jointDim_;
  std::string net_interface_;
  std::shared_ptr<StateMachine> state_machine_ = nullptr;
  std::shared_ptr<Listener> listenerPtr_;

  std::atomic<int64_t> last_msg_time_ns_{0};                       // last time for receiving lowstate data
  DataBuffer<CustomTypes::RobotBackendRawState> raw_state_buffer_; // interface with sim2real env
  std::atomic<int64_t> last_cmd_time_ns_{0};                       // last time for receiving cmd data
  DataBuffer<CustomTypes::RobotBackendAction> raw_action_buffer_;  // interface with simulate robot
  
  // keypoints visualization related
  mujoco_visualization_KeypointsMsg keypoints_msg_;
  std::unique_ptr<custom::ChannelPublisher<mujoco_visualization_KeypointsMsg>> keypoints_publisher_; 

  // mocap used msg publisher
  std::unique_ptr<custom::ChannelPublisher<MocapUE_Msg>> mocap_used_msg_publisher_; 

  CustomTypes::RobotBackendRawHandState raw_hand_state_;

  RobotConfig robot_cfg_;

  std::atomic <uint8_t> current_robot_state_{0};
  std::atomic_bool robot_state_received_{false};
};

