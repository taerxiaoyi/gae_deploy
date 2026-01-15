#include <stdexcept>
#include "utility/cli.h"
#include "utility/timer.h"
#include "utility/cxxopts.hpp"
#include "sim2/base_env_attribute.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

enum State {
    INIT,
    ROTATE,
    GRIP,
    STOP,
    PRINT,
    MOCAP
};

std::atomic<State> currentState(INIT);
std::mutex stateMutex;

// stateToString Method
const char* stateToString(State state) {
    switch (state) {
        case INIT: return "INIT";
        case ROTATE: return "ROTATE";
        case GRIP: return "GRIP";
        case STOP: return "STOP";
        case PRINT: return "PRINT";
        case MOCAP: return "MOCAP";
        default: return "UNKNOWN";
    }
}

// Monitor user's input
char getNonBlockingInput() {
    struct termios oldt, newt;
    char ch;
    int oldf;

    tcgetattr(STDIN_FILENO, &oldt); 
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);

    ch = getchar(); 

    tcsetattr(STDIN_FILENO, TCSANOW, &oldt); 
    fcntl(STDIN_FILENO, F_SETFL, oldf);

    return ch;
}

void userInputThread() {
    while (true) {
        char ch = getNonBlockingInput();
        if (ch == 'q') {
            FRC_INFO("Exiting...");
            currentState = STOP;
            break;
        } else if (ch == 'r') {
            currentState = ROTATE;
        } else if (ch == 'g') {
            currentState = GRIP;
        } else if (ch == 'p') {
            currentState = PRINT;
        } else if (ch == 's') {
            currentState = STOP;
        } else if (ch == 'm') {
            currentState = MOCAP;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100)); 
    }
}

class HandManipulation: public BaseEnvAttribute
{
public:
    HandManipulation(std::shared_ptr<BaseRobotConfig> cfg)
                    : BaseEnvAttribute(cfg)
    {   
        robot_backend_raw_hand_state_ = CustomTypes::RobotBackendRawHandState(handsDim_);
        robot_backend_hands_          = CustomTypes::RobotBackendHands(handsDim_);
        robot_backend_                = RobotBackendRegistry::instance().create(robotName_, cfg_, "eth0", hands_type_);
        robot_backend_->initHandsChannel();
        robot_backend_->getAllHandLimits(Lmin, Lmax, Rmin, Rmax);
        initHandPD();
    }

    void initHandPD(){
        const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
        robot_backend_hands_.kp.segment(0, hand_cfg.left_hand_num_dof) = hand_cfg.kp_left;
        robot_backend_hands_.kp.segment(hand_cfg.left_hand_num_dof, hand_cfg.right_hand_num_dof) = hand_cfg.kp_right;
        robot_backend_hands_.kd.segment(0, hand_cfg.left_hand_num_dof) = hand_cfg.kd_left;
        robot_backend_hands_.kd.segment(hand_cfg.left_hand_num_dof, hand_cfg.right_hand_num_dof) = hand_cfg.kd_right;
    }

    void printHandState() {
        FRC_INFO("========== Hand State ==========");
        std::ostringstream oss;
        oss << "Hand Pos: ";
        for (float v : robot_backend_raw_hand_state_.hand_pos) oss << v << " ";
        FRC_INFO(oss.str());
        FRC_INFO("==================================");
    }

    void gripHand(){
        const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
        for (int i = 0; i < hand_cfg.left_hand_num_dof; i++){
            robot_backend_hands_.joint_pos[i] = (Lmin[i] + Lmax[i]) / 2.0f;
        }
        for (int i = 0; i < hand_cfg.right_hand_num_dof; i++){
            robot_backend_hands_.joint_pos[hand_cfg.left_hand_num_dof + i] = (Rmin[i] + Rmax[i]) / 2.0f;
        }
        robot_backend_->sendHandCmd(robot_backend_hands_);
        FRC_INFO("[HandManipulation.gripHand] gripHand...");
    }

    void rotateMotors()
    {   
        static int count = 1;
        static int dir = 1;

        const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
        int L = hand_cfg.left_hand_num_dof;
        int R = hand_cfg.right_hand_num_dof;

        // left and right limits
        const float* Lmin = this->Lmin;
        const float* Lmax = this->Lmax;
        const float* Rmin = this->Rmin;
        const float* Rmax = this->Rmax;

        // left hand
        for (int i = 0; i < L; i++) {
            float range = Lmax[i] - Lmin[i];
            float mid   = (Lmax[i] + Lmin[i]) * 0.5f;
            float amp   = range * 0.5f;
            float q     = mid + amp * sin(count / 20000.0 * M_PI);
            robot_backend_hands_.joint_pos[i] = q;
        }

        // right hand
        for (int i = 0; i < R; i++) {
            float range = Rmax[i] - Rmin[i];
            float mid   = (Rmax[i] + Rmin[i]) * 0.5f;
            float amp   = range * 0.5f;
            float q     = mid + amp * sin(count / 20000.0 * M_PI);
            robot_backend_hands_.joint_pos[L + i] = q;
        }

        // update count
        count += dir;
        if (count >= 10000)  dir = -1;
        if (count <= -10000) dir = 1;
        robot_backend_->sendHandCmd(robot_backend_hands_);
        FRC_INFO("[HandManipulation.rotateMotors] rotateMotors...");
    }

    void stopMotors() {
        robot_backend_->stopHandsMotors();
    }

    void mocapMotors() {
        if (!mocap_inited_) {
            FRC_INFO("[HandManipulation.mocapMotors] Initializing Mocap subscriber...");
            mocap_subscriber_ = std::make_unique<MocapMsgSubscriber>(30.0f, 9, cfg_);
            mocap_inited_ = true;
            FRC_INFO("[HandManipulation.mocapMotors] Mocap subscriber ready");
            return;  
        }

        WR_GAE_MocapUE_Msg msg = mocap_subscriber_->subscribe();
        if (cfg_->hands_type != "dex3" || msg.fingers[0] != 1.0f) {
            FRC_INFO("[HandManipulation.mocapMotors] Skip Mocap commands!");
            return;
        };
        for (int i = 0; i < handsDim_; ++i) robot_backend_hands_.joint_pos[i] = msg.fingers[i + 1];
        robot_backend_->sendHandCmd(robot_backend_hands_);
        FRC_INFO("[HandManipulation.mocapMotors] Exec Mocap commands!");
    }

private:
    std::shared_ptr<Listener> listener_ = nullptr;
    std::unique_ptr<BaseRobotBackend> robot_backend_;
    CustomTypes::RobotBackendRawHandState robot_backend_raw_hand_state_;
    CustomTypes::RobotBackendHands robot_backend_hands_;
    std::unique_ptr<MocapMsgSubscriber> mocap_subscriber_;
    bool mocap_inited_ = false;
    const float* Lmin = nullptr;
    const float* Lmax = nullptr;
    const float* Rmin = nullptr;
    const float* Rmax = nullptr;
};

int main(int argc, char** argv) {
    std::string exec_name = std::filesystem::path(argv[0]).filename().string();
  
    struct ProgramOptions {
        std::string config_name;
        std::string hands_type;
        std::string topic_name;
    };
    ProgramOptions opts;

    try {
        cxxopts::Options options(exec_name, "Robot hand manipulation example");
        tools::addCommonRobotOptions(options);
        auto result = options.parse(argc, argv);
        if(tools::handleCommonCliFlow(result, options)) return 0;
        if (!result.count("config")) {
            FRC_INFO("[Main] \n" << options.help());
            return 0;
        }

        opts.config_name = result["config"].as<std::string>();
        opts.hands_type  = result["hands_type"].as<std::string>();
        opts.topic_name  = result["topic_name"].as<std::string>();

        cli::to_lower(opts.hands_type);
        cli::to_lower(opts.topic_name);
        
        if (opts.hands_type == "box") {
            FRC_ERROR("[Main] Not support box hands");
            return -1;
        }
    } catch (const std::exception& e) {
        FRC_ERROR("[Main] [Argument Parsing Error] " << e.what());
        return 1;
    }

    try {
        auto config = tools::loadConfig(opts.config_name);
        if (opts.topic_name == "rt") {
            config->lowcmd_topic   = config->unitree_lowcmd_topic;
            config->lowstate_topic = config->unitree_lowstate_topic;
        } else {
            config->lowcmd_topic   = config->mujoco_lowcmd_topic;
            config->lowstate_topic = config->mujoco_lowstate_topic;
        }  
        if (!opts.hands_type.empty()) config->hands_type = opts.hands_type;
        
        HandManipulation manipulate(config);
        std::thread inputThread(userInputThread);
        State lastState = INIT; 
        while (true) {
            RateLimiter rate(50.0, "hand manipulation");
            State state;
            {
                std::lock_guard<std::mutex> lock(stateMutex);
                state = currentState.load();
            }
                    
            if (state != lastState) {
                std::cout << "\n--- Current State: " << stateToString(state) << " ---\n";
                std::cout << "Commands:\n";
                std::cout << "  r - Rotate\n";
                std::cout << "  g - Grip\n";
                std::cout << "  p - Print_state\n";
                std::cout << "  m - Mocap_control\n";
                std::cout << "  s - Stop\n";
                std::cout << "  q - Quit\n";
                lastState = state; 
            }
            bool first_mocap_connection = false;
            switch (state) {
                case INIT:
                    FRC_INFO("Initializing... Waiting for Commands");
                    break;
                case ROTATE:
                    manipulate.rotateMotors();
                    break;
                case GRIP:
                    manipulate.gripHand();
                    break;
                case STOP:
                    manipulate.stopMotors();
                    break;
                case PRINT:
                    manipulate.printHandState();
                    break;
                case MOCAP: 
                    manipulate.mocapMotors();
                    break;
                default:
                    FRC_INFO("Invalid state!");
                    inputThread.join();  
                    break;
            }
            
            rate.wait();
        }
    } catch (const std::exception& e) {
        FRC_ERROR("[Main] Failed to construct hand manipulation example: " << e.what());
        return 1;
    }
    return 0;
}


