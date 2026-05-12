// ===== src/sim2/real/robot_backend/base_robot_backend.cpp =====
#include "sim2/real/robot_backend/base_robot_backend.h"

BaseRobotBackend::BaseRobotBackend(std::shared_ptr<const BaseRobotConfig> cfg, const std::string& net_interface)
: BaseHandsAttribute(cfg),
  net_interface_(net_interface),
  control_dt_(cfg->getPolicyDt()),
  jointDim_(cfg->num_actions)
{
  last_msg_time_ns_.store(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count(),
    std::memory_order_relaxed
  );
  hands_backend_ = std::make_unique<BaseHandsBackend>(cfg);
}

void BaseRobotBackend::initChannel() {
  DBG_INFO("[BaseRobotBackend.initChannel] net_interface: " << net_interface_);
  initKeypointsPublisher();
}

void BaseRobotBackend::waitForLowState() {
  FRC_INFO("[BaseRobotBackend.waitForLowState] predefine:waiting_connect_robot");
#ifdef USE_WEBCTRL
  if(cfg_->enable_webctrl){
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (raw_state_buffer_.GetCopy().tick == 0) {
      FRC_ERROR("[BaseRobotBackend.waitForLowState] predefine:failed_receive_lowstate");
    }
  }
#endif
  while (raw_state_buffer_.GetCopy().tick == 0) {
    std::this_thread::sleep_for(std::chrono::duration<double>(control_dt_));
  }
  FRC_HIGHLIGHT("[BaseRobotBackend.waitForLowState] predefine:connected_robot_success");
} 

void BaseRobotBackend::checkMsgType() {
  if(cfg_->msg_type == "hg"){
    initHgChannels();
  } else {
    FRC_ERROR("[BaseRobotBackend.checkMsgType] Invalid msg_type" << cfg_->msg_type);
    throw std::invalid_argument("Invalid msg_type: " + cfg_->msg_type);
  }
}

void BaseRobotBackend::initHandsCMDChannel() {
  if (hands_type_ == "dex3") initDex3HandsCMDChannel();
  if (hands_type_ == "inspire_dfx") initSpireHandsCMDChannel();
  if (hands_type_ == "wuji") initWujiHandsCMDChannel();
  if (hands_type_ == "brainco_revo2") initRevo2HandsCMDChannel();
}

void BaseRobotBackend::initRobotIO() {
  checkMsgType();
  initHandsCMDChannel();
}

void BaseRobotBackend::parseHandsCMD(const CustomTypes::RobotBackendHands& hands) {
  if(cfg_->hands_order_reversed){
    right_hand_pos_   = hands.joint_pos.segment(0, left_hand_num_dof_);
    left_hand_pos_    = hands.joint_pos.segment(left_hand_num_dof_, right_hand_num_dof_);
    right_hand_vel_   = hands.joint_vel.segment(0, left_hand_num_dof_);
    left_hand_vel_    = hands.joint_vel.segment(left_hand_num_dof_, right_hand_num_dof_);

    right_hand_pGain_ = hands.kp.segment(0, left_hand_num_dof_);
    left_hand_pGain_  = hands.kp.segment(left_hand_num_dof_, right_hand_num_dof_);
    right_hand_dGain_ = hands.kd.segment(0, left_hand_num_dof_);
    left_hand_dGain_  = hands.kd.segment(left_hand_num_dof_, right_hand_num_dof_);
  } else {
    left_hand_pos_    = hands.joint_pos.segment(0, left_hand_num_dof_);
    right_hand_pos_   = hands.joint_pos.segment(left_hand_num_dof_, right_hand_num_dof_);
    left_hand_vel_    = hands.joint_vel.segment(0, left_hand_num_dof_);
    right_hand_vel_   = hands.joint_vel.segment(left_hand_num_dof_, right_hand_num_dof_);

    left_hand_pGain_  = hands.kp.segment(0, left_hand_num_dof_);
    right_hand_pGain_ = hands.kp.segment(left_hand_num_dof_, right_hand_num_dof_);
    left_hand_dGain_  = hands.kd.segment(0, left_hand_num_dof_);
    right_hand_dGain_ = hands.kd.segment(left_hand_num_dof_, right_hand_num_dof_);
  }
}

void BaseRobotBackend::initHandStateChannel(){
  raw_hand_state_ = CustomTypes::RobotBackendRawHandState(handsDim_);
  raw_hands_state_buffer_.SetData(raw_hand_state_);

  if (hands_type_ == "dex3") initDex3HandStateChannel();
  if (hands_type_ == "inspire_dfx") initInspireHandStateChannel();
  if (hands_type_ == "wuji") initWujiStateChannel();
  if (hands_type_ == "brainco_revo2") initRevo2StateChannel();
}

void BaseRobotBackend::updateLastMsgTime() {
  last_msg_time_ns_.store(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count(),
    std::memory_order_relaxed
  );
} 

void BaseRobotBackend::initKeypointsPublisher() {
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
  keypoints_publisher_ = std::make_unique<custom::ChannelPublisher<mujoco_visualization_KeypointsMsg>>(cfg_->mujoco_keypoints_topic, &mujoco_visualization_KeypointsMsg_desc);
  keypoints_publisher_->InitChannel();
}

void BaseRobotBackend::publishKeypoints(const Eigen::VectorXf& keypoints) {
  if (!keypoints_publisher_) return;
  if (keypoints.size() != 90) return;
  Eigen::Map<Eigen::VectorXf>(keypoints_msg_.keypoints, 90) = keypoints;
  keypoints_publisher_->Write(keypoints_msg_);
}

bool BaseRobotBackend::getRawState(CustomTypes::RobotBackendRawState& out){
  out = raw_state_buffer_.GetCopy();
  return true;
}

bool BaseRobotBackend::isConnected() const{
  auto last = last_msg_time_ns_.load(std::memory_order_relaxed);
  return checkTimeout(last, std::chrono::milliseconds(1000));
}

bool BaseRobotBackend::checkTimeout(int64_t last_ns, std::chrono::milliseconds timeout) {
  const int64_t now_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count();

  return (now_ns - last_ns) < std::chrono::duration_cast<std::chrono::nanoseconds>(timeout).count();
}

void BaseRobotBackend::setUserInputPtr(std::shared_ptr<Listener> listener) {
  listenerPtr_ = listener;
}

bool BaseRobotBackend::getRawAction(CustomTypes::RobotBackendAction& out) {
  out = raw_action_buffer_.GetCopy();
  return true;
}

void BaseRobotBackend::initHandsStatePublisher() {
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
  hands_state_publisher_ = std::make_unique<custom::ChannelPublisher<MocapUEHandData_Msg>>(cfg_->hands_state_topic, &MocapUEHandData_Msg_desc);
  hands_state_publisher_->InitChannel();

  hands_state_msg_.dof    = hand_cfg.hands_num;
  hands_state_msg_.handid = hand_cfg.hand_id;
  DBG_INFO("[BaseRobotBackend.initHandsStatePublisher] init hands state publisher with hands type: " << hands_type_);
}

void BaseRobotBackend::publishHandsState() {
  for (int i = 0; i < handsDim_; i ++) hands_state_msg_.joints[i] = raw_hands_state_buffer_.GetCopy().hand_pos[i];
  hands_state_publisher_->Write(hands_state_msg_);
}

bool BaseRobotBackend::getRawHandState(CustomTypes::RobotBackendRawHandState& out) {
  out = raw_hands_state_buffer_.GetCopy();
  return true;
}

void BaseRobotBackend::printJoystickStatus() {
  if (listenerPtr_) listenerPtr_->printGamepadStatus();
}

BaseRobotBackend::~BaseRobotBackend() {
  if (listenerPtr_) {
    listenerPtr_->stop();
    listenerPtr_->join();
  }
}