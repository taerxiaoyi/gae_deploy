// ===== include/state_machine/StateMachine.h =====
#pragma once

#include <vector>
#include <memory>
#include "config/BaseRobotConfig.h" 
#include "types/system_defined.h"
#include "types/CustomTypes.h"
#include "utility/data_buffer.h"
#include "tasks/BaseTask.h"
#include "tasks/TaskFactory.h"
#include "hardware/listener.h"
#include "utility/timer.h"
#include "utility/tools.h"
#include "utility/logger.h"
#ifdef USE_WEBCTRL
#include "tasks/utils/mocap/WebCmdsMsg.h"
#endif

class StateMachine {
public:
    StateMachine(std::shared_ptr<const BaseRobotConfig> cfg, 
                 const std::string& device,
                 const std::vector<std::pair<std::string, char>>& registers,
                 const std::string& hands_type,
                 const std::string& inference_engine_type = "libtorch", 
                 const std::string& precision = "fp32");
                 
    void createTasks(const std::vector<std::pair<std::string, char>>& registers, 
                     const std::string& device, 
                     const std::string& inference_engine_type, 
                     const std::string& precision);
                     
    void handleKeyboardInput(char c);
    void handleGamepadInput(const CommonGamepad& gamepad);
#ifdef USE_WEBCTRL
    void handleWebCommandInput(const WR_GAE_WebCmds_Msg& web_command);
#endif
    void step();
    void stepWarmUp();
    
    void setInputPtr(std::shared_ptr<Listener> listener) {listenerPtr_ = listener; }
    std::shared_ptr<DataBuffer<robotStatus>> getRobotStatusBufferPtr() const {return _robotStatusBuffer;}
    std::shared_ptr<DataBuffer<jointCMD>> getJointCMDBufferPtr() const {return _jointCMDBuffer;}
    const Eigen::VectorXf& getTaskVisualization();
    
protected:
    void getRawObs();
    void packJointAction();
    
    std::shared_ptr<const BaseRobotConfig> cfg_; 
    std::shared_ptr<Listener> listenerPtr_;
    std::mutex key_state_lock_;

    int _jointNum;
    int _handsNum;
    std::string hands_type_;
    std::shared_ptr<DataBuffer<robotStatus>> _robotStatusBuffer;
    std::shared_ptr<DataBuffer<jointCMD>> _jointCMDBuffer;

    CustomTypes::Action robotAction;
    CustomTypes::RobotData robotData;
    
    std::string current_task_;
    std::vector<std::string> task_name_list_;
    std::unordered_map<std::string, std::shared_ptr<BaseTask>> tasks_;
    std::unordered_map<std::string, char> task_key_map_;
    std::mutex task_lock_;
};
