// ===== src/sim2/base_env.cpp =====
#include "sim2/base_env.h"

BaseEnv::BaseEnv(std::shared_ptr<const BaseRobotConfig> cfg,
                 const std::string& hands_type,
                 std::shared_ptr<StateMachine> state_machine)
    : BaseEnvAttribute(cfg, hands_type),
     state_machine_(state_machine),
     jointCMDBufferPtr_(state_machine->getJointCMDBufferPtr()),
     robotStatusBufferPtr_(state_machine_->getRobotStatusBufferPtr())
{
    if (cfg_->hand_map.find(hands_type_) == cfg_->hand_map.end()) {
        throw std::runtime_error("[BaseEnv.Const] Unknown hands_type: " + hands_type_);
    }

    custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
    infinfo_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_InfInfo_Msg>>("WR/InfInfo", &WR_GAE_InfInfo_Msg_desc);
    infinfo_publisher_->InitChannel();
}

void BaseEnv::initWorld() {
    BaseEnvAttribute::computeModelDimensions();
    BaseEnvAttribute::loadHandsConfig();
    BaseEnvAttribute::printConfingInfo();
    initState();
}

void BaseEnv::initState() {
    BaseEnvAttribute::setZeroState();
    BaseEnvAttribute::setPDGain();
}

void BaseEnv::warmUpOnce() {
    // forward policy
    if (state_machine_) {
        state_machine_->stepWarmUp();
    }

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

    int print_interval = cfg_->print_interval;
    while (isRunning()) {
        // == 状态机 step ==
        if (state_machine_) {
            auto t_start = std::chrono::high_resolution_clock::now();
            state_machine_->step();
            auto t_end = std::chrono::high_resolution_clock::now();

            double dt = std::chrono::duration<double, std::milli>(t_end - t_start).count();
            run_sum_us += dt;
            run_sum_sq_us += dt * dt;
            ++run_count;

            if (run_count % print_interval == 0) {
                double avg = run_sum_us / run_count;
                double stddev = std::sqrt(run_sum_sq_us / run_count - avg * avg);
                FRC_INFO("[StateMachine.step] " << print_interval << " steps AVG: " << avg << " ms | STDDEV: " << stddev << " ms");
                infInfoPublish(avg, stddev);
                run_sum_us = run_sum_sq_us = run_count = 0;  // reset
            }
        }

        // == 等待动作 ==
        auto actionPtr = jointCMDBufferPtr_->GetData();
        while (!actionPtr) {
            FRC_INFO("[BaseEnv.runControlLoop] Waiting For actions!");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            actionPtr = jointCMDBufferPtr_->GetData();
        }

        {
            std::lock_guard<std::mutex> lock(action_lock_);
            const auto& cmd = *actionPtr;
            applyAction(cmd);  // 委托子类执行
        }
        controlTimer.wait();
    }
}

void BaseEnv::infInfoPublish(const double &latency, const double &stddev) {
    if (!infinfo_publisher_) return;
    
    WR_GAE_InfInfo_Msg infinfo_msg;
    infinfo_msg.latency = latency;
    infinfo_msg.stddev = stddev;
    infinfo_msg.timestamp = static_cast<long>(
        std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::system_clock::now().time_since_epoch()
        ).count()
    );
    // 发布 DDS 消息
    infinfo_publisher_->Write(infinfo_msg);
}

