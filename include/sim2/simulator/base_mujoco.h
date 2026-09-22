// ===== include/sim2/simulator/base_mujoco.h =====
#pragma once

#include <string>
#include <vector>
#include <mutex>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include "utility/tools.h"
#include "types/CustomTypes.h"

struct JointLimit {
  std::string name;
  double lower; // rad
  double upper; // rad
};

class BaseMujoco {
public:
  BaseMujoco();
  virtual ~BaseMujoco();
  void loadXMLFile(std::string xml_path);
  void setSimulationTimestep(double sim_dt);
  void launchViewer(std::string viewer_title = "MuJoCo Simulation");
  void setZeroGravity();
  void disableConstraints();
  void disableContacts();
  void renderFrame();
  bool isViewerRunning() const;

  void stepSimulation(int num_substeps);
  virtual void computeAndApplyActuation(){};

  void applyStateCommand(const CustomTypes::MujocoStateCmd& cmd);
  
  void getJointsLimits();
  const std::vector<JointLimit>& getJointLimits() const {
    return joint_limits_;
  }

protected:
  mjModel* mj_model_ = nullptr;
  mjData* mj_data_ = nullptr;
  GLFWwindow* window_ = nullptr;
  mjvCamera cam_;
  mjvOption opt_;
  mjvScene scn_;
  mjrContext con_;
  bool headless_ = false;

  std::vector<JointLimit> joint_limits_;
};