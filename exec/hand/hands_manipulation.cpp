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
    CLOSE,
    CLOSE_FINGERS,
    OPEN,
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
        case CLOSE: return "CLOSE";
        case CLOSE_FINGERS: return "CLOSE_FINGERS";
        case OPEN: return "OPEN";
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
        } else if (ch == 'o') {
            currentState = OPEN;
        } else if (ch == 'c') {
            currentState = CLOSE;
        } else if (ch == 'f') {
            currentState = CLOSE_FINGERS;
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
        robot_backend_                = RobotBackendRegistry::instance().create(cfg_, "eth0");
        robot_backend_->initHandsChannel();
        if (cfg_->enable_hands_state_publish) robot_backend_->initHandsStatePublisher();
        
        hands_backend_ = std::make_unique<BaseHandsBackend>(cfg);
        hands_backend_->getRealHandsLimits(Lmin, Lmax, Rmin, Rmax);
        initHandPD();
    }

    void initHandPD(){
        BaseEnvAttribute::initAttribute();
        robot_backend_hands_.kp.segment(0, left_hand_num_dof_) = leftHandPGain;
        robot_backend_hands_.kp.segment(left_hand_num_dof_, right_hand_num_dof_) = rightHandPGain;
        robot_backend_hands_.kd.segment(0, left_hand_num_dof_) = leftHandDGain;
        robot_backend_hands_.kd.segment(left_hand_num_dof_, right_hand_num_dof_) = rightHandDGain;
    }

    void publishHandState() {
        if (cfg_->enable_hands_state_publish) robot_backend_->publishHandsState();
    }

    void printHandState() {
        robot_backend_->getRawHandState(robot_backend_raw_hand_state_);
        FRC_INFO("========== Hand State ==========");
        std::ostringstream oss;
        oss << "Hand Pos: ";
        for (float v : robot_backend_raw_hand_state_.hand_pos) oss << v << " ";
        FRC_INFO(oss.str());
        FRC_INFO("==================================");
    }

    void openHand(){
        hands_backend_->getMocapOpenHandsAction(robot_backend_hands_);
        hands_backend_->processHandsAction(robot_backend_hands_);
        robot_backend_->sendHandCmd(robot_backend_hands_);
        FRC_INFO("[HandManipulation.openHand] openHand...");
    }

    void gripHand(){
        hands_backend_->getMocapGripHandsAction(robot_backend_hands_);
        hands_backend_->processHandsAction(robot_backend_hands_);
        robot_backend_->sendHandCmd(robot_backend_hands_);
        FRC_INFO("[HandManipulation.gripHand] gripHand...");
    }
    
    void closeFingers(){
        hands_backend_->getMocapCloseFingersAction(robot_backend_hands_);
        hands_backend_->processHandsAction(robot_backend_hands_);
        robot_backend_->sendHandCmd(robot_backend_hands_);
        FRC_INFO("[HandManipulation.closeFingers] closeFingers...");
    }

    void closeHand(){
        hands_backend_->getMocapCloseHandsAction(robot_backend_hands_);
        hands_backend_->processHandsAction(robot_backend_hands_);
        robot_backend_->sendHandCmd(robot_backend_hands_);
        FRC_INFO("[HandManipulation.closeHand] closeHand...");
    }

    void rotateMotors(){
        static auto start_time = std::chrono::steady_clock::now();

        auto now = std::chrono::steady_clock::now();
        float t = std::chrono::duration<float>(now - start_time).count();

        float freq = 0.5f;
        float omega = 2.0f * M_PI * freq;

        int L = left_hand_num_dof_;
        int R = right_hand_num_dof_;

        // left
        for (int i = 0; i < L; i++) {
            float range = Lmax[i] - Lmin[i];
            float mid   = (Lmax[i] + Lmin[i]) * 0.5f;
            float amp   = range * 0.5f;

            robot_backend_hands_.joint_pos[i] = mid + amp * sin(omega * t);
        }

        // right
        for (int i = 0; i < R; i++) {
            float range = Rmax[i] - Rmin[i];
            float mid   = (Rmax[i] + Rmin[i]) * 0.5f;
            float amp   = range * 0.5f;

            robot_backend_hands_.joint_pos[L + i] = mid + amp * sin(omega * t);
        }

        robot_backend_->sendHandCmd(robot_backend_hands_);
    }

    void stopMotors() {
        robot_backend_->stopHandsMotors();
    }

    void mocapMotors() {
        if (!mocap_inited_) {
            FRC_INFO("[HandManipulation.mocapMotors] Initializing Mocap subscriber...");
            mocap_subscriber_ = std::make_unique<MocapMsgSubscriber>(cfg_, false, true, false);
            mocap_inited_ = true;
            FRC_INFO("[HandManipulation.mocapMotors] Mocap subscriber ready");
            return;  
        }

        auto msg = mocap_subscriber_->subscribeHand();
        if (msg.enable) for (int i = 0; i < handsDim_; ++i) robot_backend_hands_.joint_pos[i] = msg.joints[i];
        hands_backend_->processHandsAction(robot_backend_hands_);
        robot_backend_->sendHandCmd(robot_backend_hands_);
        std::ostringstream oss;
        oss << "Mocap hand pos: ";
        for (float v : robot_backend_hands_.joint_pos) oss << v << " ";
        FRC_INFO(oss.str());
    }

private:
    std::shared_ptr<Listener> listener_ = nullptr;
    std::unique_ptr<BaseRobotBackend> robot_backend_;
    std::unique_ptr<BaseHandsBackend> hands_backend_;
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
        bool hands_order_reversed;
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

        opts.config_name            = result["config"].as<std::string>();
        opts.hands_type             = result["hands_type"].as<std::string>();
        opts.topic_name             = result["topic_name"].as<std::string>();
        opts.hands_order_reversed   = result["hands_order_reversed"].as<bool>();
        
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
        if (opts.hands_order_reversed) config->hands_order_reversed = opts.hands_order_reversed;
        
        HandManipulation manipulate(config);
        std::thread inputThread(userInputThread);
        State lastState = INIT; 

        RateLimiter rate(config->hands_control_hz, "hands control loop");
        while (true) {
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
                std::cout << "  f - Close Fingers Only\n";
                std::cout << "  c - Close\n";
                std::cout << "  o - Open\n";
                std::cout << "  p - Print Hands State\n";
                std::cout << "  m - Mocap Hands Control\n";
                std::cout << "  s - Stop\n";
                std::cout << "  q - Quit\n";
                lastState = state; 
            }
            bool first_mocap_connection = false;
            manipulate.publishHandState();
            
            switch (state) {
                case INIT:
                    static int init_cnt = 0;
                    if(++init_cnt % 200 == 0) FRC_INFO("Initializing... Waiting for Commands");
                    break;
                case ROTATE:
                    manipulate.rotateMotors();
                    break;
                case GRIP:
                    manipulate.gripHand();
                    break;
                case CLOSE:
                    manipulate.closeHand();
                    break;
                case CLOSE_FINGERS:
                    manipulate.closeFingers();
                    break;
                case OPEN:
                    manipulate.openHand();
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


