// ===== src/sim2/base_env.cpp =====
#include "sim2/base_env.h"

BaseEnv::BaseEnv(std::shared_ptr<const BaseRobotConfig> cfg,
                 std::shared_ptr<StateMachine> state_machine)
    : BaseEnvAttribute(cfg),
     state_machine_(state_machine),
     jointCMDBufferPtr_(state_machine->getJointCMDBufferPtr()),
     robotStatusBufferPtr_(state_machine_->getRobotStatusBufferPtr()),
     mujocoStateCMDBufferPtr_(state_machine_->getMujocoStateCMDBufferPtr())
{
    hands_backend_       = HandsBackendRegistry::instance().create(cfg);
    if(cfg->enable_head_gimbal_control) head_gimbal_backend_ = HeadGimbalBackendRegistry::instance().create(cfg);
}

void BaseEnv::initWorld() {
    BaseEnvAttribute::initAttribute();
}

void BaseEnv::warmUpOnce() {
    // forward policy
    if (state_machine_) state_machine_->stepWarmUp();

    // get action but not apply
    auto actionPtr = jointCMDBufferPtr_->GetData();
    if (actionPtr) {
        std::lock_guard<std::mutex> lock(action_lock_);
        // const auto& cmd = *actionPtr;
        // applyAction(cmd); 
    }
}

void BaseEnv::runControlLoop() {
    RateLimiter controlTimer(1.0 / control_dt_, "main loop");
    update_runtime_phase(RuntimePhase::PolicyRunning);
    
    int print_interval = cfg_->print_interval;
    while (isRunning()) {
        // == state machine step ==
        if (state_machine_) {
            auto t_start = std::chrono::high_resolution_clock::now();
            if(checkIsGaeMode()) {
                state_machine_->step();
            } else {
                state_machine_->stepWarmUp();
            }
            auto t_end = std::chrono::high_resolution_clock::now();

            double dt = std::chrono::duration<double, std::milli>(t_end - t_start).count();
            run_sum_us += dt;
            run_sum_sq_us += dt * dt;
            ++run_count;

            if (print_interval > 0 && run_count % print_interval == 0) {
                double avg = run_sum_us / run_count;
                double stddev = std::sqrt(run_sum_sq_us / run_count - avg * avg);
                FRC_INFO("[StateMachine.step] predefine:inference_info" << print_interval << " steps AVG: " << avg << " ms | STDDEV: " << stddev << " ms");
                run_sum_us = run_sum_sq_us = run_count = 0;  // reset
                RuntimeStatus::instance().setInferenceLatencyMs(avg);
            }
        }

        // == wait for action ==
        auto actionPtr = jointCMDBufferPtr_->GetData();
        while (!actionPtr && isRunning()) {
            FRC_INFO("[BaseEnv.runControlLoop] Waiting For actions!");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            actionPtr = jointCMDBufferPtr_->GetData();
        }

        if (!isRunning()) break;
        
        {
            std::lock_guard<std::mutex> lock(action_lock_);
            const auto& cmd = *actionPtr;
            applyAction(cmd); // let child class actuate
        }
        controlTimer.wait();
    }
}

void BaseEnv::parseCMDData(const jointCMD& cmd, bool getHandsData){
    memcpy(pTarget.data(),   cmd.data.position, sizeof(float) * actuatorDim_);
    memcpy(vTarget.data(),   cmd.data.velocity, sizeof(float) * actuatorDim_);
    memcpy(fullPGain.data(), cmd.data.kp, sizeof(float) * actuatorDim_);
    memcpy(fullDGain.data(), cmd.data.kd, sizeof(float) * actuatorDim_);

    // resolveCompatibilitySplit
    if (getHandsData){
        std::tie(jointPTarget, handsPTarget)    = tools::resolveCompatibilitySplit(pTarget, joint_split_index_);
        std::tie(jointVTarget, handsVTarget)    = tools::resolveCompatibilitySplit(vTarget, joint_split_index_);
        std::tie(jointPGain, handsPGain)        = tools::resolveCompatibilitySplit(fullPGain, joint_split_index_);
        std::tie(jointDGain, handsDGain)        = tools::resolveCompatibilitySplit(fullDGain, joint_split_index_);
    } else {
        Eigen::VectorXf tmpHandsPTarget, tmpHandsVTarget, tmpHandsPGain, tmpHandsDGain;
        std::tie(jointPTarget, tmpHandsPTarget)    = tools::resolveCompatibilitySplit(pTarget, joint_split_index_);
        std::tie(jointVTarget, tmpHandsVTarget)    = tools::resolveCompatibilitySplit(vTarget, joint_split_index_);
        std::tie(jointPGain, tmpHandsPGain)        = tools::resolveCompatibilitySplit(fullPGain, joint_split_index_);
        std::tie(jointDGain, tmpHandsDGain)        = tools::resolveCompatibilitySplit(fullDGain, joint_split_index_);
    }
}

void BaseEnv::handsControlLoop(){
    RateLimiter handsControlTimer(cfg_->hands_control_hz, "hands control loop");
    DBG_INFO("[BaseEnv.handsControlLoop] Hands control loop started with frequency: " << cfg_->hands_control_hz << " Hz");

    robot_backend_hands_ = CustomTypes::RobotBackendHands(handsDim_);
    robot_backend_hands_.kp.head(left_hand_num_dof_)  = leftHandPGain;
    robot_backend_hands_.kp.tail(right_hand_num_dof_) = rightHandPGain;
    robot_backend_hands_.kd.head(left_hand_num_dof_)  = leftHandDGain;
    robot_backend_hands_.kd.tail(right_hand_num_dof_) = rightHandDGain;

    hands_mocap_subscriber_ = std::make_unique<MocapMsgSubscriber>(cfg_, false, true, false);
    while (isRunning()) {
        auto msg = hands_mocap_subscriber_->subscribeHand();
        if (msg.enable) for (int i = 0; i < handsDim_; ++i) robot_backend_hands_.joint_pos[i] = msg.joints[i];
        hands_backend_->processHandsAction(robot_backend_hands_);
        sendHandsAction();
        handsControlTimer.wait();
    }
}

void BaseEnv::headGimbalControlLoop(){
    RateLimiter headGimbalControlTimer(cfg_->head_gimbal_control_hz, "head gimbal control loop");
    DBG_INFO("[BaseEnv.headGimbalControlLoop] Head gimbal control loop started with frequency: " << cfg_->head_gimbal_control_hz << " Hz");

    head_gimbal_mocap_subscriber_ = std::make_unique<MocapMsgSubscriber>(cfg_, false, false, false, true);
    while (isRunning()) {
        auto msg = head_gimbal_mocap_subscriber_->subscribeHeadGimbal();
        for (int i =0; i < 3; ++i) head_gimbal_backend_raw_cmd_.RPY[i] = msg.op_value[i];
        head_gimbal_backend_->sendGimbalCmd(head_gimbal_backend_raw_cmd_);
        headGimbalControlTimer.wait();
    }
}

void BaseEnv::stop() { 
    running_.store(false);
    if (hands_thread_.joinable()) hands_thread_.join();
    if (head_gimbal_thread_.joinable()) head_gimbal_thread_.join();
}  

void BaseEnv::update_runtime_phase(RuntimePhase phase) {
    RuntimeStatus::instance().setPhase(phase);
}