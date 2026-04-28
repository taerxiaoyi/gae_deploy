// ===== src/sim2/real/robot_backend/base_robot_backend.cpp =====
#include "sim2/real/robot_backend/base_robot_backend.h"

BaseRobotBackend::BaseRobotBackend(std::shared_ptr<const BaseRobotConfig> cfg, const std::string& net_interface)
: cfg_(cfg),
  net_interface_(net_interface),
  control_dt_(cfg->getPolicyDt()),
  jointDim_(cfg->num_actions),
  handsDim_(cfg->getHandsConfig(cfg->hands_type).hands_num),
  hands_type_(cfg->hands_type)
{
  loadHandsConfig();
  last_msg_time_ns_.store(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count(),
    std::memory_order_relaxed
  );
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

void BaseRobotBackend::loadHandsConfig() {
  hand_cfg = cfg_->getHandsConfig(hands_type_);
  left_hand_num_dof_   = hand_cfg.left_hand_num_dof;
  right_hand_num_dof_  = hand_cfg.right_hand_num_dof;
  joint_concat_index_  = hand_cfg.joint_concat_index;
  joint_split_index_   = hand_cfg.joint_split_index;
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
  left_hand_pos_    = hands.joint_pos.segment(0, left_hand_num_dof_);
  right_hand_pos_   = hands.joint_pos.segment(left_hand_num_dof_, right_hand_num_dof_);
  left_hand_vel_    = hands.joint_vel.segment(0, left_hand_num_dof_);
  right_hand_vel_   = hands.joint_vel.segment(left_hand_num_dof_, right_hand_num_dof_);

  left_hand_pGain_  = hands.kp.segment(0, left_hand_num_dof_);
  right_hand_pGain_ = hands.kp.segment(left_hand_num_dof_, right_hand_num_dof_);
  left_hand_dGain_  = hands.kd.segment(0, left_hand_num_dof_);
  right_hand_dGain_ = hands.kd.segment(left_hand_num_dof_, right_hand_num_dof_);

  const float* Lmin;
  const float* Lmax;
  const float* Rmin;
  const float* Rmax;
  getRealHandsLimits(Lmin, Lmax, Rmin, Rmax);

  if (cfg_->normalize_hands_input){
    for (int i = 0; i < handsDim_ / 2; ++i) {
      left_hand_pos_[i]  = tools::map01ToJoint(left_hand_pos_[i], Lmin[i], Lmax[i], hand_cfg.reversed);
      right_hand_pos_[i] = tools::map01ToJoint(right_hand_pos_[i], Rmin[i], Rmax[i], hand_cfg.reversed);
    }
  }

  for (int i = 0; i < handsDim_ / 2; ++i) {
    left_hand_pos_[i]  = tools::clip(left_hand_pos_[i], Lmin[i], Lmax[i]);
    right_hand_pos_[i] = tools::clip(right_hand_pos_[i], Rmin[i], Rmax[i]);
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

void BaseRobotBackend::getHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const {
  if (cfg_->normalize_hands_input){
    getCommonHandsLimits(min_left, max_left, min_right, max_right);
  } else {
    getRealHandsLimits(min_left, max_left, min_right, max_right);
  }
}

void BaseRobotBackend::getCommonHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const {
  min_left  = common_minLimits_left;
  max_left  = common_maxLimits_left;
  min_right = common_minLimits_right;
  max_right = common_maxLimits_right;
}

void BaseRobotBackend::getRealHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const {
  if (hands_type_ == "dex3"){
    min_left  = dex3_minLimits_left;
    max_left  = dex3_maxLimits_left;
    min_right = dex3_minLimits_right;
    max_right = dex3_maxLimits_right;
  } else if (hands_type_ == "inspire_dfx") {
    min_left  = inspire_minLimits_left;
    max_left  = inspire_maxLimits_left;
    min_right = inspire_minLimits_right;
    max_right = inspire_maxLimits_right;
  } else if (hands_type_ == "wuji") {
    min_left  = wuji_minLimits_left;
    max_left  = wuji_maxLimits_left;
    min_right = wuji_minLimits_right;
    max_right = wuji_maxLimits_right;
  } else if (hands_type_ == "brainco_revo2") {
    min_left  = revo2_minLimits_left;
    max_left  = revo2_maxLimits_left;
    min_right = revo2_minLimits_right;
    max_right = revo2_maxLimits_right;
  }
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
