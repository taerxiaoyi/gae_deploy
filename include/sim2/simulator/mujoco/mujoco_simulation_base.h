#pragma once

#include <string>
#include <thread>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include "utility/tools.h"

#include "sim2/simulator/mujoco/glfw_adapter.h"
#include "sim2/simulator/mujoco/simulate.h"
#include "sim2/simulator/mujoco/array_safety.h"

#define MUJOCO_PLUGIN_DIR "mujoco_plugin"

namespace mj = ::mujoco;
namespace mju = ::mujoco::sample_util;
using Seconds = std::chrono::duration<double>;

class MujocoSimulationBase{
public:
  explicit MujocoSimulationBase(const std::string& model_path);
  void PhysicsThread(mj::Simulate* sim, const char* filename);
  void run();
  virtual void computeAndApplyActuation(){};
  virtual void fetchData(){};
  
protected:
  mjModel* mj_model_ = nullptr;
  mjData* mj_data_ = nullptr;
  GLFWwindow* window_ = nullptr;
  mjvCamera cam_{};
  mjvOption opt_{};
  mjvScene scn_{};
  mjrContext con_{};
  mjvPerturb pert_{};
  std::unique_ptr<mj::Simulate> sim_;
  std::thread physics_thread_;

private:
  std::string model_path_;
  // constants
  const double syncMisalign = 0.1;        // maximum mis-alignment before re-sync (simulation seconds)
  const double simRefreshFraction = 0.7;  // fraction of refresh available for simulation
  static const int kErrorLength = 1024;   // load error string length

private:
  void scanPluginLibraries();
  std::string getExecutableDir();
  const char* Diverged(int disableflags, const mjData* d);
  mjModel* LoadModel(const char* file, mj::Simulate& sim);
  void PhysicsLoop(mj::Simulate& sim);
};