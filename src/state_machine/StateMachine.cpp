// ===== src/state_machine/StateMachine.cpp =====
#include "state_machine/StateMachine.h"

StateMachine::StateMachine(std::shared_ptr<const BaseRobotConfig> cfg, 
                           const std::string& device,
                           const std::vector<std::pair<std::string, char>>& registers,
                           const std::string& inference_engine_type,
                           const std::string& precision)
                           : cfg_(cfg),
                             jointDim_(cfg->num_actions),
                             handsDim_(cfg->getHandsConfig(cfg->hands_type).hands_num)
{
  actuatorDim_ = jointDim_ + handsDim_;
  // interface with robot
  robot_status_buffer_     = std::make_shared<DataBuffer<robotStatus>>();
  joint_cmd_buffer_        = std::make_shared<DataBuffer<jointCMD>>();

  // initialization
  robot_action_            = CustomTypes::zeroAction(jointDim_, handsDim_);
  robot_data_              = CustomTypes::zeroData(jointDim_, handsDim_);
  log_robot_action_copy_   = CustomTypes::zeroAction(jointDim_, handsDim_);
  log_robot_data_copy_     = CustomTypes::zeroData(jointDim_, handsDim_);

  // create tasks
  createTasks(registers, device, inference_engine_type, precision);

  // data recorder
  startLog();

  custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
  kpkd_pub = std::make_unique<custom::ChannelPublisher<WR_GAE_KPKD_Msg>>("WR/KPKD", &WR_GAE_KPKD_Msg_desc );
  kpkd_pub->InitChannel();

  kpkd_sub = std::make_unique<custom::ChannelSubscriber<WR_GAE_KPKD_Msg>>("WR/KPKD", &WR_GAE_KPKD_Msg_desc,
      [this](const WR_GAE_KPKD_Msg& msg) { this->subKPKDHandler(msg); }
  );
  kpkd_sub->InitChannel(); 
}

void StateMachine::subKPKDHandler(const WR_GAE_KPKD_Msg& msg) {
    if (msg.enable) {
        FRC_INFO("[StateMachine.subKPKDHandler] Received KPKD message with enable: " << msg.enable << ", joint_num: " << msg.joint_num);
        kpkd_msg_ = msg; 
    } else {    
        FRC_INFO("[StateMachine.subKPKDHandler] Received KPKD message with enable: " << msg.enable << ", ignoring.");
    }
}

void StateMachine::pubKPKD() {
}

void StateMachine::createTasks(const std::vector<std::pair<std::string, char>>& registers, 
                               const std::string& device, 
                               const std::string& inference_engine_type, 
                               const std::string& precision)
{
  // check if task_name is available and create tasks
  for (const auto& [task_name, key] : registers) {
    if (!TaskFactory::exists(task_name)) {
      FRC_ERROR("[StateMachine.createTasks] Invalid task name: " << task_name);
      auto available = TaskFactory::getAvailableTaskNames();
      std::ostringstream oss;
      oss << "[StateMachine.createTasks] Available task names: ";
      for (size_t i = 0; i < available.size(); ++i) {
          oss << available[i];
          if (i != available.size() - 1) oss << " | ";
      }
      FRC_ERROR(oss.str());
      throw std::runtime_error("Invalid task name: " + task_name);
    }
    FRC_INFO("[StateMachine.createTasks] Create task: " << task_name);
    auto task = TaskFactory::create(task_name, cfg_, device, cfg_->hands_type, inference_engine_type, precision);
    tasks_[task_name] = task;
    task_key_map_[task_name] = key;
    task_name_list_.push_back(task_name);
  }
  
  // print all available tasks
  std::ostringstream oss;
  oss << "[StateMachine.createTasks] Available Tasks: ";
  for (const auto& r : task_name_list_) oss << r << " ";
  DBG_INFO(oss.str());

  // default activate the first task
  if (!task_name_list_.empty()) {
    current_task_ = task_name_list_.front();  
    FRC_INFO("[StateMachine.createTasks] Current active task: " << current_task_);
  } else {
    FRC_ERROR("[StateMachine.createTasks] No tasks registered in StateMachine");
    throw std::runtime_error("No tasks registered in StateMachine.");
  }

  // if only one task
  single_task_mode_ = (tasks_.size() <= 1);
}

void StateMachine::startLog(){
  if (log_running_ || !cfg_->enable_log) return;

  csv::Session::init(cfg_->log_path);
  std::vector<std::string> header{"time"};
  header.push_back("current task");
  for(int i=0; i<jointDim_; ++i) header.push_back("joint_pos_" + std::to_string(i));
  for(int i=0; i<jointDim_; ++i) header.push_back("joint_vel_" + std::to_string(i));
  for(int i=0; i<jointDim_; ++i) header.push_back("target_pos_" + std::to_string(i));
  if(handsDim_>0){
    for(int i=0; i<handsDim_; ++i) header.push_back("hands_pos_" + std::to_string(i));
    for(int i=0; i<handsDim_; ++i) header.push_back("hands_vel_" + std::to_string(i));
    for(int i=0; i<handsDim_; ++i) header.push_back("target_hands_pos_" + std::to_string(i));
  }
  header.insert(header.end(), {
    "cmd_x","cmd_y","cmd_yaw",
    "base_accx","base_accy","base_accz",
    "base_wx","base_wy","base_wz",
    "q_w", "q_x", "q_y", "q_z"
  });
  log_writer_.openInSession("state", header);
  log_running_ = true;

  log_thread_ = std::thread([this](){
    uint64_t last_seq = 0;
    int flush_counter = 0;
    std::unique_lock<std::mutex> lk(log_lock_);

    while (log_running_) {
      // wait until log_seq_ change or exit
      log_cv_.wait(lk, [this, &last_seq]{
        return !log_running_ || log_seq_ != last_seq;
      });
      if (!log_running_) break;

      writeLogLine();
      last_seq = log_seq_;

      if (++flush_counter >= 100) { // batch flush
        log_writer_.flush();
        flush_counter = 0;
        DBG_INFO("[StateMachine.startLog] Log flushed to file.");
      }
    }

    log_writer_.flush();
    log_writer_.close();
  });
}

void StateMachine::writeLogLine(){
  const auto& log_robot_data   = log_robot_data_copy_;
  const auto& log_robot_action = log_robot_action_copy_;

  std::vector<std::string> row;
  if(handsDim_ > 0){
    row.reserve(1 + 1 + jointDim_*3 + handsDim_*3 + 3 + 3 + 4);
  }else{
    row.reserve(1 + 1 + jointDim_*3 + 3 + 3 + 4);
  }
  row.emplace_back(tools::now_str());
  row.emplace_back(current_task_);
  for(int i=0; i<jointDim_; ++i) row.emplace_back(std::to_string(log_robot_data.joint_pos[i]));
  for(int i=0; i<jointDim_; ++i) row.emplace_back(std::to_string(log_robot_data.joint_vel[i]));
  for(int i=0; i<jointDim_; ++i) row.emplace_back(std::to_string(log_robot_action.motorPosition[i]));
  if(handsDim_>0){
    for(int i=0; i<handsDim_; ++i) row.emplace_back(std::to_string(log_robot_data.hands_joint_pos[i]));
    for(int i=0; i<handsDim_; ++i) row.emplace_back(std::to_string(log_robot_data.hands_joint_vel[i]));
    for(int i=0; i<handsDim_; ++i) row.emplace_back(std::to_string(log_robot_action.handsPosition[i]));
  }
  for(int i=0; i<3; ++i) row.emplace_back(std::to_string(log_robot_data.targetCMD[i]));
  for(int i=0; i<3; ++i) row.emplace_back(std::to_string(log_robot_data.root_lin_acc[i]));
  for(int i=0; i<3; ++i) row.emplace_back(std::to_string(log_robot_data.root_ang_vel[i]));
  for(int i=0; i<4; ++i) row.emplace_back(std::to_string(log_robot_data.root_rot[i]));
  
  log_writer_.writeRow(row);
}

void StateMachine::handleKeyboardInput(char c) {
  if (c == '\0') {
    return;
  }
  // 1. Switch to specific task by key
  if(!single_task_mode_){
    for (const auto& [task_name, key] : task_key_map_) {
      if (c == key) {
        {
          std::lock_guard<std::mutex> lock(task_lock_);
          if(current_task_ != task_name){
            current_task_ = task_name;
            tasks_[current_task_]->reset();
            FRC_HIGHLIGHT("[StateMachine.handleKeyboardInput] Switched to task: " << current_task_);
          } else {
            FRC_HIGHLIGHT("[StateMachine.handleKeyboardInput] Current task (Switch): " << current_task_);
          }
        }
        {
          std::lock_guard<std::mutex> key_lock(key_state_lock_);
          if(listenerPtr_) listenerPtr_->clearKeyboardInput();
        }
        return;
      }
    }
  }

  // 2. Cycle to next task with 'v'
  if (!single_task_mode_ && c == 'v') {
    std::lock_guard<std::mutex> lock(task_lock_);
    auto it = std::find(task_name_list_.begin(), task_name_list_.end(), current_task_);
    if (it != task_name_list_.end()) {
      size_t idx = (std::distance(task_name_list_.begin(), it) + 1) % task_name_list_.size();
      if(current_task_ != task_name_list_[idx]){
        current_task_ = task_name_list_[idx];
        tasks_[current_task_]->reset();
        FRC_HIGHLIGHT("[StateMachine.handleKeyboardInput] Cycled to task: " << current_task_);
      } else {
        FRC_HIGHLIGHT("[StateMachine.handleKeyboardInput] Current task (Cycle): " << current_task_);
      }
    }
    {
      std::lock_guard<std::mutex> key_lock(key_state_lock_);
      if(listenerPtr_) listenerPtr_->clearKeyboardInput();
    }
    return;
  }

  // 3. Current task handles other keys
  if (c != '\0') {
    std::lock_guard<std::mutex> lock(task_lock_);
    FRC_INFO("[StateMachine.handleKeyboardInput] Current Task: " << current_task_);
    if(tasks_.count(current_task_)){
      tasks_[current_task_]->resolveKeyboardInput(c, robot_data_);
    }
    {
      std::lock_guard<std::mutex> key_lock(key_state_lock_);
      if(listenerPtr_) listenerPtr_->clearKeyboardInput();
    }
  }
}

void StateMachine::handleGamepadInput(const CommonGamepad& gamepad) {
  // cycle task
  if(!single_task_mode_ && gamepad.cycle_task_btn.on_press){
    std::lock_guard<std::mutex> lock(task_lock_);
    auto it = std::find(task_name_list_.begin(), task_name_list_.end(), current_task_);
    if (it != task_name_list_.end()) {
      size_t idx = (std::distance(task_name_list_.begin(), it) + 1) % task_name_list_.size();
      if(current_task_ != task_name_list_[idx]){
        current_task_ = task_name_list_[idx];
        tasks_[current_task_]->reset();
        FRC_HIGHLIGHT("[StateMachine.handleGamepadInput] Cycled to task: " << current_task_);
      } else {
        FRC_HIGHLIGHT("[StateMachine.handleGamepadInput] Current task (Cycle): " << current_task_);
      }
    }
    return;
  }

  {
    std::lock_guard<std::mutex> lock(task_lock_);
    if(tasks_.count(current_task_)){
      tasks_[current_task_]->resolveGamepadInput(gamepad, robot_data_);
    }
  }
}

void StateMachine::copyLogData(){
  if(log_running_){
    std::lock_guard<std::mutex> lk(log_lock_);
    log_robot_data_copy_   = robot_data_;
    log_robot_action_copy_ = robot_action_;
    ++log_seq_;
    log_cv_.notify_one();
  }
}

void StateMachine::step() {
  getRawObs();
  {
    std::lock_guard<std::mutex> lock(task_lock_);
    if(tasks_.count(current_task_)){
      robot_action_ = tasks_[current_task_]->getAction(robot_data_);
    }
  }
  copyLogData();
  packJointAction();
}

void StateMachine::stepWarmUp() {
  getRawObs();
  {
    std::lock_guard<std::mutex> lock(task_lock_);
    if(tasks_.count(current_task_)){
      robot_action_ = tasks_[current_task_]->getActionWarmUp(robot_data_);
    }
  }
  copyLogData();
  packJointAction();
}

void StateMachine::getRawObs() {
  assert(robot_status_buffer_ != nullptr);
  auto status_ptr = robot_status_buffer_->GetData();
  while (!status_ptr) { // waiting for joint_cmd get value
    FRC_INFO("[StateMachine.getRawObs] Waiting for robotStatusBuffer...");
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    status_ptr = robot_status_buffer_->GetData();  // retry get
  }

  const auto& status                = *status_ptr;  // get data
  robot_data_.timestamp             = status.data.timestamp;
  robot_data_.root_xyz              = Eigen::Map<const Eigen::Vector3f>(status.data.position);
  robot_data_.root_rot              = Eigen::Map<const Eigen::Vector4f>(status.data.position + 3);
  robot_data_.root_lin_vel          = Eigen::Map<const Eigen::Vector3f>(status.data.velocity);
  robot_data_.root_ang_vel          = Eigen::Map<const Eigen::Vector3f>(status.data.velocity + 3);

  const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
  Eigen::Map<const Eigen::VectorXf> joint_pos_full(status.data.position + 7, actuatorDim_);
  auto [joint_pos, hands_joint_pos] = tools::resolveCompatibilitySplit(joint_pos_full, hand_cfg.joint_split_index);
  robot_data_.joint_pos             = joint_pos;
  robot_data_.hands_joint_pos       = hands_joint_pos;

  Eigen::Map<const Eigen::VectorXf> joint_vel_full(status.data.velocity + 6, actuatorDim_);
  auto [joint_vel, hands_joint_vel] = tools::resolveCompatibilitySplit(joint_vel_full, hand_cfg.joint_split_index);
  robot_data_.joint_vel             = joint_vel;
  robot_data_.hands_joint_vel       = hands_joint_vel;

  Eigen::Map<const Eigen::VectorXf> joint_torques_full(status.data.jointTorques, actuatorDim_);
  auto [joint_torques, hands_joint_torques] = tools::resolveCompatibilitySplit(joint_torques_full, hand_cfg.joint_split_index);
  robot_data_.joint_torques                 = joint_torques;
  robot_data_.hands_joint_torques           = hands_joint_torques;
} 

void StateMachine::packJointAction(){
  assert(joint_cmd_buffer_ != nullptr);
  jointCMD cmd;
  
  cmd.data.timestamp = robot_action_.timestamp;
  
  const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
  Eigen::VectorXf full_position(actuatorDim_);
  full_position << robot_action_.motorPosition, robot_action_.handsPosition;
  Eigen::VectorXf resolved_full_position = tools::resolveCompatibilityConcat(full_position, hand_cfg.joint_concat_index);
  memcpy(cmd.data.position, resolved_full_position.data(), actuatorDim_ * sizeof(float));
  
  Eigen::VectorXf full_velocity(actuatorDim_);
  full_velocity << robot_action_.motorVelocity, robot_action_.handsVelocity;
  Eigen::VectorXf resolved_full_velocity = tools::resolveCompatibilityConcat(full_velocity, hand_cfg.joint_concat_index);
  memcpy(cmd.data.velocity, resolved_full_velocity.data(), actuatorDim_ * sizeof(float));

  Eigen::VectorXf full_kp(actuatorDim_);
  full_kp << robot_action_.kP, robot_action_.handskP;
  Eigen::VectorXf resolved_full_kp = tools::resolveCompatibilityConcat(full_kp, hand_cfg.joint_concat_index);
  memcpy(cmd.data.kp, resolved_full_kp.data(), actuatorDim_ * sizeof(float));

  Eigen::VectorXf full_kd(actuatorDim_);
  full_kd << robot_action_.kD, robot_action_.handskD;
  Eigen::VectorXf resolved_full_kd = tools::resolveCompatibilityConcat(full_kd, hand_cfg.joint_concat_index);
  memcpy(cmd.data.kd, resolved_full_kd.data(), actuatorDim_ * sizeof(float));

  if (kpkd_msg_.enable) {
    memcpy(cmd.data.kp, kpkd_msg_.kp, actuatorDim_ * sizeof(float));
    memcpy(cmd.data.kd, kpkd_msg_.kd, actuatorDim_ * sizeof(float));
  }

  joint_cmd_buffer_->SetData(cmd);
}

const Eigen::VectorXf& StateMachine::getTaskVisualization() {
  std::lock_guard<std::mutex> lock(task_lock_);
  return tasks_[current_task_]->getVisualization();
}

MocapUE_Msg StateMachine::getTaskMocapMsg() {
  std::lock_guard<std::mutex> lock(task_lock_);
  return tasks_[current_task_]->getMocapUEMsg();
}

void StateMachine::changeTaskFlags() {
  std::lock_guard<std::mutex> lock(task_lock_);
  tasks_[current_task_]->changeFlags();
}

StateMachine::~StateMachine() {
  if(log_running_){
    log_running_ = false;
    log_cv_.notify_all();
    if (log_thread_.joinable()) log_thread_.join();
  }
}