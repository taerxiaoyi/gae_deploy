// ===== include/sim2/simulator/base_mujoco.h =====
#pragma once

#include <mutex>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include "utility/tools.h"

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
  
protected:
  mjModel* mj_model_ = nullptr;
  mjData* mj_data_ = nullptr;
  GLFWwindow* window_ = nullptr;
  mjvCamera cam_;
  mjvOption opt_;
  mjvScene scn_;
  mjrContext con_;
  bool headless_ = false;
};