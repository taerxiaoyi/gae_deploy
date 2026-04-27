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
  void loadHandsConfig();
  void checkMsgType();
  void initRobotIO();
  virtual void shutdownMotionService() {};
  virtual void initHgChannels() = 0;
  
  void parseHandsCMD(const CustomTypes::RobotBackendHands& hands);
  virtual void initChannel() = 0;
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
  void getHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const;
  void getCommonHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const;
  void getRealHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const;
  virtual void stopHandsMotors() {};

protected:
  // hands related
  HandConfig hand_cfg;
  std::string hands_type_;
  int left_hand_num_dof_, right_hand_num_dof_;
  Eigen::VectorXi joint_concat_index_;
  std::unordered_map<std::string, Eigen::VectorXi> joint_split_index_;
  Eigen::VectorXf left_hand_pos_, right_hand_pos_;
  Eigen::VectorXf left_hand_vel_, right_hand_vel_;
  Eigen::VectorXf left_hand_pGain_, right_hand_pGain_;
  Eigen::VectorXf left_hand_dGain_, right_hand_dGain_;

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

protected:
  static constexpr float common_maxLimits_left[6]  = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
  static constexpr float common_minLimits_left[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
  static constexpr float common_maxLimits_right[6] = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
  static constexpr float common_minLimits_right[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

  static constexpr float dex3_maxLimits_left[7]  = { 1.05f, 1.05f, 1.75f, 0.f, 0.f, 0.f, 0.f };
  static constexpr float dex3_minLimits_left[7]  = {-1.05f, -0.724f, 0.f, -1.57f, -1.75f, -1.57f, -1.75f};
  static constexpr float dex3_maxLimits_right[7] = { 1.05f, 0.742f, 0.f, 1.57f, 1.75f, 1.57f, 1.75f };
  static constexpr float dex3_minLimits_right[7] = {-1.05f, -1.05f, -1.75f, 0.f, 0.f, 0.f, 0.f };

  static constexpr float inspire_maxLimits_left[6]  = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
  static constexpr float inspire_minLimits_left[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
  static constexpr float inspire_maxLimits_right[6] = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
  static constexpr float inspire_minLimits_right[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

  static constexpr float wuji_maxLimits_left[20]  = { 1.6837f,  0.9271f,  1.6719f,  1.6404f,  1.6104f,  0.3889f,  1.6747f,  1.6344f,  1.625f,   0.3959f,
                                                  1.6789f,  1.6558f,  1.6212f,  0.3394f,  1.6631f,  1.6689f,  1.6145f,  0.36f,    1.6195f,  1.6611f};
  static constexpr float wuji_minLimits_left[20]  = {-0.0268f, -0.2206f, -0.5629f, -0.5698f, -0.2826f, -0.3889f, -0.5388f, -0.5944f, -0.2772f, -0.3959f, 
                                                -0.5444f, -0.5853f, -0.2824f, -0.43f,   -0.5431f, -0.5464f, -0.2847f, -0.4298f, -0.5968f, -0.5766f};

  static constexpr float wuji_maxLimits_right[20] = { 1.6925f,  0.9796f,  1.6443f,  1.6382f,  1.619f,   0.3808f,  1.6535f,  1.6941f,  1.6192f,  0.3381f, 
                                                  1.6325f,  1.6871f,  1.6366f,  0.355f,   1.6425f,  1.6703f,  1.644f,   0.3713f,  1.6713f,  1.664f};                                
  static constexpr float wuji_minLimits_right[20] = {-0.0868f, -0.1793f, -0.591f,  -0.5825f, -0.2857f, -0.4456f, -0.5624f, -0.5495f, -0.2875f, -0.4957f, 
                                                -0.6078f, -0.56f,   -0.2711f, -0.4504f, -0.5712f, -0.5635f, -0.2629f, -0.4003f, -0.5434f, -0.5824f};

  static constexpr float revo2_maxLimits_left[6]  = { 1000.0f, 1000.0f, 1000.0f, 1000.0f, 1000.f, 1000.0f };
  static constexpr float revo2_minLimits_left[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
  static constexpr float revo2_maxLimits_right[6] = { 1000.0f, 1000.0f, 1000.0f, 1000.0f, 1000.f, 1000.0f };
  static constexpr float revo2_minLimits_right[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
};

