// sim2/simulator/base_mujoco.cpp
#include "sim2/simulator/base_mujoco.h"

BaseMujoco::BaseMujoco()
{
  tools::checkMujucoVersion();
}

void BaseMujoco::loadXMLFile(std::string xml_path){
  char error[1000] = "";
  mj_model_ = mj_loadXML(xml_path.c_str(), nullptr, error, 1000);
  if (!mj_model_) {
    FRC_ERROR("[BaseMujoco.loadXMLFile] Failed to load XML: " << error);
    std::exit(EXIT_FAILURE);
  }
  FRC_INFO("[BaseMujoco.loadXMLFile] Load xml file: " << xml_path.c_str());
  mj_data_ = mj_makeData(mj_model_);

  std::ostringstream oss;
  for (int i = 0; i < mj_model_->nq; ++i) oss << mj_data_->qpos[i] << " ";
  FRC_INFO("[BaseMujoco.loadXMLFile] Initial qpos from XML: " <<oss.str());

  DBG_INFO("[BaseMujoco.loadXMLFile] Total nq = " << mj_model_->nq);
  DBG_INFO("[BaseMujoco.loadXMLFile] Total nv = " << mj_model_->nv);
  DBG_INFO("[BaseMujoco.loadXMLFile] Total njnt = " << mj_model_->njnt);
  DBG_INFO("[BaseMujoco.loadXMLFile] Total actuator = " << mj_model_->nu);
}

void BaseMujoco::setSimulationTimestep(double sim_dt) {
  if (sim_dt <= 0.0) {
    throw std::invalid_argument("[BaseMujoco.setSimulationTimestep] sim_dt must be > 0");
  }
  if (mj_model_) {
    mj_model_->opt.timestep = sim_dt;
  }
  FRC_INFO("[BaseMujoco.setSimulationTimestep] Simulation timestep set to " << sim_dt << " s");
}

void BaseMujoco::launchViewer(std::string viewer_title){
  if (headless_) {
    FRC_INFO("[BaseMujoco.launchViewer] Headless mode enabled. Skipping GUI setup.");
    return;
  } 
  if (!glfwInit()) mju_error("Could not initialize GLFW");
  window_ = glfwCreateWindow(1200, 900, viewer_title.c_str(), NULL, NULL);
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

      auto* mgr = static_cast<BaseMujoco*>(glfwGetWindowUserPointer(window));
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
      auto* mgr = static_cast<BaseMujoco*>(glfwGetWindowUserPointer(window));
      if (!mgr) return;
      mjv_moveCamera(mgr->mj_model_, mjMOUSE_ZOOM, 0.0, -0.05 * yoffset, &mgr->scn_, &mgr->cam_);
  });

  FRC_INFO("[BaseMujoco.launchViewer] GLFW Initialized");
  FRC_INFO("[BaseMujoco.launchViewer] GLFW Window: " << window_);
}

void BaseMujoco::setZeroGravity() {
  mju_zero3(mj_model_->opt.gravity);
}

void BaseMujoco::disableConstraints(){
  if(mj_model_){
    mj_model_->opt.disableflags |= mjDSBL_CONSTRAINT;
  }
}

void BaseMujoco::disableContacts(){
  if(mj_model_){
    mj_model_->opt.disableflags |= mjDSBL_CONTACT;
  }
}

void BaseMujoco::renderFrame(){
  if (!headless_) {
    mjv_updateScene(mj_model_, mj_data_, &opt_, nullptr, &cam_, mjCAT_ALL, &scn_);
    int width, height;
    glfwGetFramebufferSize(window_, &width, &height);
    mjr_render({0, 0, width, height}, &scn_, &con_);
    glfwSwapBuffers(window_);
    glfwPollEvents();
  }
}

void BaseMujoco::stepSimulation(int num_substeps){
  for (int i = 0; i < int(num_substeps); i++) {
    {   // or use mjcb_control to simplify this 
      // std::lock_guard<std::mutex> stateLock(state_lock_);  
      mj_step1(mj_model_, mj_data_); // step1: get latest qpos/qvel/contact 
    }
    computeAndApplyActuation();
    {
      // std::lock_guard<std::mutex> stateLock(state_lock_); 
      mj_step2(mj_model_, mj_data_);  // step2: step simulation
    }
  }
}

bool BaseMujoco::isViewerRunning() const{
  return window_ != nullptr && !glfwWindowShouldClose(window_);
}

BaseMujoco::~BaseMujoco(){
  if (mj_data_) {
    mj_deleteData(mj_data_);
    mj_data_ = nullptr;
  }
  if (mj_model_) {
    mj_deleteModel(mj_model_);
    mj_model_ = nullptr;
  }
  if (!headless_) {
    mjv_freeScene(&scn_);
    mjr_freeContext(&con_);
    if (isViewerRunning()) {
      glfwDestroyWindow(window_);
      window_ = nullptr;
    }
    glfwTerminate();
  }
}