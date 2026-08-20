// ===== include/state_machine/StateMachine.h =====
#pragma once

#include <atomic>
#include <thread>
#include <chrono>
#include <vector>
#include <condition_variable>
#include "config/BaseRobotConfig.h" 
#include "types/system_defined.h"
#include "types/CustomTypes.h"
#include "tasks/TaskFactory.h"
#include "utility/timer.h"
#include "utility/data_buffer.h"
#include "utility/csv_recorder.hpp"
#include "client/msg/KPKDMsg.h"
#ifdef USE_WEBCTRL
#include "client/msg/WebCmdsMsg.h"
#endif
#include "custom/robot/channel/channel_publisher.hpp"
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

class StateMachine {
public:
    StateMachine(std::shared_ptr<const BaseRobotConfig> cfg, 
                 const std::string& device,
                 const std::vector<std::pair<std::string, char>>& registers,
                 const std::string& inference_engine_type = "libtorch", 
                 const std::string& precision = "fp32");
    ~StateMachine();

    void createTasks(const std::vector<std::pair<std::string, char>>& registers, 
                     const std::string& device, 
                     const std::string& inference_engine_type, 
                     const std::string& precision);
                     
    void handleKeyboardInput(char c);
    void handleGamepadInput(const CommonGamepad& gamepad);
    void step();
    void stepWarmUp();
    void setInputPtr(std::shared_ptr<Listener> listener) {listenerPtr_ = listener; }
    std::shared_ptr<DataBuffer<robotStatus>> getRobotStatusBufferPtr() const {return robot_status_buffer_;}
    std::shared_ptr<DataBuffer<jointCMD>> getJointCMDBufferPtr() const {return joint_cmd_buffer_;}
    const Eigen::VectorXf& getTaskVisualization();
    MocapUE_Msg getTaskMocapMsg();
    void changeTaskFlags();

    // log related
    void startLog();
    void writeLogLine();
    void copyLogData();

    void pubKPKD(); 
    void subKPKDHandler(const WR_GAE_KPKD_Msg& msg); 
    
protected:
    void getRawObs();
    void packJointAction();
    
    std::shared_ptr<const BaseRobotConfig> cfg_; 
    std::shared_ptr<Listener> listenerPtr_;
    std::mutex key_state_lock_;

    int jointDim_, handsDim_, actuatorDim_;
    std::shared_ptr<DataBuffer<robotStatus>> robot_status_buffer_;
    std::shared_ptr<DataBuffer<jointCMD>> joint_cmd_buffer_;

    CustomTypes::Action robot_action_;
    CustomTypes::RobotData robot_data_;
    
    bool single_task_mode_ = false;
    std::string current_task_;
    std::vector<std::string> task_name_list_;
    std::unordered_map<std::string, std::shared_ptr<BaseTask>> tasks_;
    std::unordered_map<std::string, char> task_key_map_;
    std::mutex task_lock_;

    // log related
    CustomTypes::RobotData log_robot_data_copy_;
    CustomTypes::Action log_robot_action_copy_;
    csv::Writer log_writer_;
    std::thread log_thread_;
    std::mutex log_lock_;
    std::condition_variable log_cv_;
    uint64_t log_seq_{0};
    std::atomic<bool> log_running_{false};

    WR_GAE_KPKD_Msg kpkd_msg_{0};
    std::unique_ptr<custom::ChannelSubscriber<WR_GAE_KPKD_Msg>> kpkd_sub;
    std::unique_ptr<custom::ChannelPublisher<WR_GAE_KPKD_Msg>> kpkd_pub; 
};



