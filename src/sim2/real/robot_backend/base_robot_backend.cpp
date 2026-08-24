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

  // robot cfg related
  robot_cfg_ = cfg->getRobotConfig(cfg->robot_name);
}

void BaseRobotBackend::initChannel() {
  DBG_INFO("[BaseRobotBackend.initChannel] net_interface: " << net_interface_);
  initKeypointsPublisher();
  initMocapUsedMsgPublisher();
}

void BaseRobotBackend::waitForLowState() {
  FRC_INFO("[BaseRobotBackend.waitForLowState] predefine:waiting_connect_robot");
  RuntimeStatus::instance().setPhase(RuntimePhase::WaitingRobotState);
#ifdef USE_WEBCTRL
  if(cfg_->enable_webctrl){
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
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

void BaseRobotBackend::updateLastMsgTime() {
  last_msg_time_ns_.store(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count(),
    std::memory_order_relaxed
  );
} 

void BaseRobotBackend::updateLastCmdTime() {
  last_cmd_time_ns_.store(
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

void BaseRobotBackend::initMocapUsedMsgPublisher() {
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
  mocap_used_msg_publisher_ = std::make_unique<custom::ChannelPublisher<MocapUE_Msg>>(cfg_->mocap_ue5_response_topic, &MocapUE_Msg_desc);
  mocap_used_msg_publisher_->InitChannel();
}

void BaseRobotBackend::publishKeypoints(const Eigen::VectorXf& keypoints) {
  if (!keypoints_publisher_) return;
  if (keypoints.size() <= 0 || keypoints.size() > 90 || keypoints.size() % 3 != 0) return;

  Eigen::Map<Eigen::VectorXf> message_keypoints(keypoints_msg_.keypoints, 90);
  message_keypoints.setZero();
  message_keypoints.head(keypoints.size()) = keypoints;
  keypoints_publisher_->Write(keypoints_msg_);
}

void BaseRobotBackend::publishMocapUsedMsg(const MocapUE_Msg& mocpaue_msg) {
  mocap_used_msg_publisher_->Write(mocpaue_msg);
}

bool BaseRobotBackend::getRawState(CustomTypes::RobotBackendRawState& out){
  out = raw_state_buffer_.GetCopy();
  return true;
}

bool BaseRobotBackend::isConnected() const{
  auto last = last_msg_time_ns_.load(std::memory_order_relaxed);
  return checkTimeout(last, std::chrono::milliseconds(1000));
}

bool BaseRobotBackend::isPolicyAlive() const{
  auto last = last_cmd_time_ns_.load(std::memory_order_relaxed);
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

void BaseRobotBackend::printRobotStatus() {
  FRC_INFO("[BaseRobotBackend.printRobotStatus]========== Robot Status ==========");
  auto robot_backend_raw_state = raw_state_buffer_.GetCopy();

  // Current Robot State
  FRC_INFO("Current Robot State: " << static_cast<int>(current_robot_state_.load()));

  // Tick
  FRC_INFO("Tick: " << robot_backend_raw_state.tick);

  // IMU quaternion
  FRC_INFO("IMU Quaternion: ["
        << robot_backend_raw_state.root_quat[0] << ", "
        << robot_backend_raw_state.root_quat[1] << ", "
        << robot_backend_raw_state.root_quat[2] << ", "
        << robot_backend_raw_state.root_quat[3] << "]");

  // IMU accelerometer
  FRC_INFO("IMU Accelerometer: ["
        << robot_backend_raw_state.root_lin_acc[0] << ", "
        << robot_backend_raw_state.root_lin_acc[1] << ", "
        << robot_backend_raw_state.root_lin_acc[2] << "]");

  // IMU gyro
  FRC_INFO("IMU Gyro: ["
        << robot_backend_raw_state.root_ang_vel[0] << ", "
        << robot_backend_raw_state.root_ang_vel[1] << ", "
        << robot_backend_raw_state.root_ang_vel[2] << "]");

  // Joint pos
  {
    std::ostringstream oss;
    oss << "Joint Pos: ";
    for (int i = 0; i < jointDim_; ++i) oss << robot_backend_raw_state.joint_pos[i] << " ";
    FRC_INFO(oss.str());
  }

  // Joint vel
  {
    std::ostringstream oss;
    oss << "Joint Vel: ";
    for (int i = 0; i < jointDim_; ++i) oss << robot_backend_raw_state.joint_vel[i] << " ";
    FRC_INFO(oss.str());
  }
  FRC_INFO("==================================");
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
