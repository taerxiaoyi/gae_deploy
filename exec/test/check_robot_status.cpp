#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <stdexcept>
#include <thread>
#include <random>
#include "utility/cli.h"
#include "utility/tools.h"
#include "utility/timer.h"
#include "utility/cxxopts.hpp"
#include "sim2/real/robot_backend/robot_backend_registry.h"

class MinimalMujocoViewer {
public:
    MinimalMujocoViewer(std::shared_ptr<BaseRobotConfig> cfg,
                        const std::string& hands_type)
        :cfg_(cfg), 
        hands_type_(hands_type),
        robot_name_(cfg->robot_name),
        simulation_dt_(cfg->simulation_dt),
        control_dt_(cfg->getPolicyDt()),
        jointDim_(cfg_->num_actions),
        handsDim_(cfg->hand_map.at(hands_type).hands_num)
    {
        tools::checkMujucoVersion();
        initWorld();
        initState();
        robot_backend_->waitForLowState();
        launchServer();
    }

    void initWorld() {
        char error[1000] = "";
        const std::string& xml_path = (hands_type_ == "dex3") ? cfg_->xml_with_hand_path : cfg_->xml_path;
        mj_model_ = mj_loadXML(xml_path.c_str(), nullptr, error, 1000);
        if (!mj_model_) {
            FRC_ERROR("[MinimalMujocoViewer.initWorld] Failed to load XML: " << error);
            std::exit(1);
        }
        mj_data_ = mj_makeData(mj_model_);
        mj_model_->opt.timestep = simulation_dt_;
        mj_model_->opt.disableflags |= mjDSBL_CONSTRAINT;
        mj_model_->opt.disableflags |= mjDSBL_CONTACT;
        mju_zero3(mj_model_->opt.gravity);

        actuatorDim_ = jointDim_ + handsDim_; 
        gcDim_ = actuatorDim_ + 7;
        gvDim_ = actuatorDim_ + 6;

        FRC_INFO("[MinimalMujocoViewer.initWorld] Loaded robot: " << robot_name_ << " with XML: " << xml_path.c_str());
        FRC_INFO("[MinimalMujocoViewer.initWorld] generalize Coordinate dimensions: " << gcDim_);
        FRC_INFO("[MinimalMujocoViewer.initWorld] generalize Vel dimensions: " << gvDim_);
        FRC_INFO("[MinimalMujocoViewer.initWorld] Joint Dim: " << jointDim_ << ", Hands Dim: " << handsDim_);
        FRC_INFO("[MinimalMujocoViewer.initWorld] Initial qpos from XML:");
        std::ostringstream oss;
        for (int i = 0; i < gcDim_; ++i)
            oss << mj_data_->qpos[i] << " ";
        FRC_INFO("[MinimalMujocoViewer.initWorld] XML Pos: " <<oss.str());

        robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
        robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, 0);
        robot_backend_           = RobotBackendRegistry::instance().create(robot_name_, cfg_, "eth0", "box");
        robot_backend_->initHgLowstateChannels();
    }
    
    void initState() {
        gc_.setZero(gcDim_);
        gv_.setZero(gvDim_);     
        jointPGain.setZero(jointDim_); 
        jointDGain.setZero(jointDim_); 
        pTarget.setZero(jointDim_); 
        vTarget.setZero(jointDim_); 
        tauCmd.setZero(jointDim_); 
    }

    void launchServer() {
        if (!glfwInit()) mju_error("Could not initialize GLFW");
        window_ = glfwCreateWindow(1200, 900, "MuJoCo Simulation", NULL, NULL);
        if (!window_) mju_error("Could not create GLFW window");
        glfwMakeContextCurrent(window_);
        glfwSwapInterval(1);
        
        // initialize visualization data structures
        mjv_defaultCamera(&cam_);
        mjv_defaultOption(&opt_);
        mjv_defaultScene(&scn_);
        mjr_defaultContext(&con_);
        
        // create scene and context
        mjv_makeScene(mj_model_, &scn_, 2000);
        mjr_makeContext(mj_model_, &con_, mjFONTSCALE_150);

        // 给 GLFW 窗口设置 user pointer
        glfwSetWindowUserPointer(window_, this);

        // 鼠标拖动控制视角
        glfwSetCursorPosCallback(window_, [](GLFWwindow* window, double xpos, double ypos) {
            static bool first_move = true;
            static double lastx = 0.0, lasty = 0.0;

            auto* mgr = static_cast<MinimalMujocoViewer*>(glfwGetWindowUserPointer(window));
            if (!mgr) return;

            if (first_move) {
            lastx = xpos;
            lasty = ypos;
            first_move = false;
            }

            // 判断哪个按键被按下，决定动作类型
            mjtMouse action = mjMOUSE_NONE;
            if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS)
            action = mjMOUSE_ROTATE_V;
            else if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS)
            action = mjMOUSE_MOVE_V;
            else if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS)
            action = mjMOUSE_ZOOM;

            if (action != mjMOUSE_NONE) {
            int width, height;
            glfwGetWindowSize(window, &width, &height);
            double dx = xpos - lastx;
            double dy = ypos - lasty;
            mjv_moveCamera(mgr->mj_model_, action, dx / height, dy / height, &mgr->scn_, &mgr->cam_);
            }

            lastx = xpos;
            lasty = ypos;
        });

        // 鼠标滚轮缩放
        glfwSetScrollCallback(window_, [](GLFWwindow* window, double xoffset, double yoffset) {
            auto* mgr = static_cast<MinimalMujocoViewer*>(glfwGetWindowUserPointer(window));
            if (!mgr) return;
            mjv_moveCamera(mgr->mj_model_, mjMOUSE_ZOOM, 0.0, -0.05 * yoffset, &mgr->scn_, &mgr->cam_);
        });

        FRC_INFO("[MinimalMujocoViewer.launchServer] GLFW Initialized");
        FRC_INFO("[MinimalMujocoViewer.launchServer] GLFW Window: " << window_);
    }
    
    void integrate() {
        Timer worldTimer(control_dt_);
        while (!glfwWindowShouldClose(window_)) {
            {
                if(!robot_backend_->getRawState(robot_backend_raw_state_)) return;
                
                Eigen::Vector3f rootPos = Eigen::Vector3f::Zero();  // currently set 0
                Eigen::Vector3f rootVel = Eigen::Vector3f::Zero();  // currently set 0
                rootPos[2] = 1.2;

                // Insert Root Pose 
                gc_.segment(0, 3) = rootPos;
                gc_.segment(3, 4) = robot_backend_raw_state_.root_quat;
                // Insert Root Velocity 
                gv_.segment(0, 3) = rootVel;
                gv_.segment(3, 3) = robot_backend_raw_state_.root_ang_vel;
                
                // Hands State (TODO)
                Eigen::VectorXf handsJointPos = Eigen::VectorXf::Zero(handsDim_);
                Eigen::VectorXf handsJointVel = Eigen::VectorXf::Zero(handsDim_);
                
                // construct full_position and full_velocity（joint + hands）
                Eigen::VectorXf full_position = tools::concatJointAndHand(robot_backend_raw_state_.joint_pos, handsJointPos, jointDim_, handsDim_);
                Eigen::VectorXf full_velocity = tools::concatJointAndHand(robot_backend_raw_state_.joint_vel, handsJointVel, jointDim_, handsDim_);
                
                if (handsDim_ > 0) { // reorder hands position
                    gc_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_position, cfg_->hand_map.at(hands_type_).joint_concat_index);
                    gv_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_velocity, cfg_->hand_map.at(hands_type_).joint_concat_index);
                } else {
                    gc_.tail(actuatorDim_) = full_position;
                    gv_.tail(actuatorDim_) = full_velocity;
                }
                for (int i = 0; i < mj_model_->nq; ++i) {
                    mj_data_->qpos[i] = static_cast<double>(gc_[i]);
                }
                for (int i = 0; i < mj_model_->nv; ++i) {
                    mj_data_->qvel[i] = static_cast<double>(gv_[i]);
                }
            }
            worldTimer.wait();
        }
    }

    void renderLoop() {
        Timer renderTimer(control_dt_);
        while (!glfwWindowShouldClose(window_)) {
            {
                std::lock_guard<std::mutex> lock(state_lock_);
                mj_step(mj_model_, mj_data_); 
                mjv_updateScene(mj_model_, mj_data_, &opt_, nullptr, &cam_, mjCAT_ALL, &scn_);
                int width, height;
                glfwGetFramebufferSize(window_, &width, &height);
                mjr_render({0, 0, width, height}, &scn_, &con_);
            }
            glfwSwapBuffers(window_);
            glfwPollEvents();
            renderTimer.wait();
        }
    }

    ~MinimalMujocoViewer() {
        if (mj_data_) mj_deleteData(mj_data_);
        if (mj_model_) mj_deleteModel(mj_model_);
        mjv_freeScene(&scn_);
        mjr_freeContext(&con_);
        if (window_) glfwDestroyWindow(window_);
        glfwTerminate();
    }

private:
    std::shared_ptr<BaseRobotConfig> cfg_ = nullptr;
    std::string robot_name_;
    std::string hands_type_;
    float simulation_dt_ = 5e-4;
    float control_dt_;
    int gcDim_, gvDim_, jointDim_, handsDim_, actuatorDim_;
    Eigen::VectorXf gc_, gv_;
    Eigen::VectorXf pTarget, vTarget;
    Eigen::VectorXf jointPGain, jointDGain;
    Eigen::VectorXf tauCmd;
    std::mutex state_lock_;

    // MuJoCo core members
    mjModel* mj_model_ = nullptr;
    mjData* mj_data_ = nullptr;
    GLFWwindow* window_ = nullptr;
    mjvCamera cam_;
    mjvOption opt_;
    mjvScene scn_;
    mjrContext con_;

    std::unique_ptr<BaseRobotBackend> robot_backend_;
    CustomTypes::RobotBackendRawState robot_backend_raw_state_;
    CustomTypes::RobotBackendAction   robot_backend_action_;
};

std::shared_ptr<BaseRobotConfig> config = nullptr;

int main(int argc, char** argv) {
    std::string exec_name = std::filesystem::path(argv[0]).filename().string();
  
    struct ProgramOptions {
        std::string config_name;
        std::string hands_type;
        std::string topic_name;
        bool headless;
    };
    ProgramOptions opts;

    try {
        cxxopts::Options options(exec_name, "Check robot input and visualize using Mujoco viewer");
        options.add_options()
            ("c,config", "Config name (e.g., g1_eman)", cxxopts::value<std::string>())
            ("hands_type", "hands_type type: box | dex3", cxxopts::value<std::string>()->default_value("box"))
            ("topic_name", "Topic prefix: mujoco | rt", cxxopts::value<std::string>()->default_value("mujoco"))
            ("v,version", "Show version information")
            ("h,help", "Print usage");

        auto result = options.parse(argc, argv);

        if (result.count("version") || result.count("v")) {
            FRC_INFO("[Main] Current Policy Deploy Version: " << POLICY_DEPLOY_VERSION_STR);
            return 0;
        }

        if (result.count("help") || !result.count("config")) {
            FRC_INFO("[Main] \n" << options.help());
            return 0;
        }

        // parse arguments
        opts.config_name = result["config"].as<std::string>();
        opts.hands_type = result["hands_type"].as<std::string>();
        opts.topic_name = result["topic_name"].as<std::string>();

        // lowercase string args
        cli::to_lower(opts.hands_type);
        cli::to_lower(opts.topic_name);

    } catch (const std::exception& e) {
        FRC_ERROR("[Main] [Argument Parsing Error] " << e.what());
        return 1;
    }

    try {
        config = tools::loadConfig(opts.config_name);
        // change topic name according to topic name type
        if (opts.topic_name == "rt") {
            config->lowcmd_topic   = config->unitree_lowcmd_topic;
            config->lowstate_topic = config->unitree_lowstate_topic;
        } else {
            config->lowcmd_topic   = config->mujoco_lowcmd_topic;
            config->lowstate_topic = config->mujoco_lowstate_topic;
        }
    
        MinimalMujocoViewer viewer(config, opts.hands_type);
        std::thread integrate_thread(&MinimalMujocoViewer::integrate, &viewer);
        viewer.renderLoop();
        integrate_thread.join();
    } catch (const std::exception& e) {
        FRC_ERROR("[Main] Failed to construct MinimalMujocoViewer: " << e.what());
        return 1;
    }
    return 0;
}
