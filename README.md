# policy_deploy

## Dependencies
Ensure the following packages and libraries are installed:
- [LibTorch](https://pytorch.org/get-started/locally/) (option)
- glfw3: `sudo apt install libglfw3-dev` (option)
- [TensorRT](https://developer.nvidia.com/tensorrt)(option)
- SDL2: `sudo apt install libsdl2-dev` (option)
 
## Environment Variables
Before building the project, make sure to set the following environment variables to point to the correct library paths:
```sh
# Set the LibTorch directory
export LIBTORCH_DIR=/path/to/libtorch
# Set the TensorRT directory
export TENSORRT_DIR=/path/to/TensorRT
```

## Executables Overview
1. check_robot_status.cpp

A standalone tool to verify whether the G1 robot's state data received via DDS matches the MuJoCo simulation data.

Useful for debugging and data consistency checks.
`./check_robot_status`

2. g1.cpp

Main control entry, supporting two execution modes:
```sh
Usage:
  g1 [OPTION...]

  -m, --mode arg        Mode: sim2mujoco or sim2real
  -c, --config arg      Config name: g1_eman
      --headless        Run in headless mode (no GUI)
  -d, --device arg      Device to use: cpu or cuda (default: cpu)
  -n, --net arg         Network interface name for sim2real (default: eth0)
      --engine arg      Inference engine type: libtorch | tensorrt 
                        (default: libtorch)
      --precision arg   Inference precision: fp32 | fp16 | int8 (default: 
                        fp32)
      --hands_type arg  hands_type type: box | dex3 (default: box)
      --topic_name arg  Topic prefix: mujoco | rt (default: mujoco)
  -v, --version         Show version information
  -h, --help            Show help
```

Mode 1: Sim2Mujoco (Simulation Deployment)
Note: This need to install glfw3. 

Deploys the trained policy into a MuJoCo-based simulated environment.
`./g1 -m sim2mujoco -c g1_eman -d cpu --headless `

Available robot model options:
- g1_eman

Mode 2: Sim2Real (Real Robot Deployment)

Deploys the policy onto the real G1 robot and controls it via DDS.
` ./g1 -m sim2real -c g1_eman --net [net_interface] --engine tensorrt --topic_name rt`

Parameters:
- g1_eman: Currently, only this robot configuration is supported for real deployment.
- net_interface: Network interface used for communication, e.g., eno1, wlan0.
- engine: policy inference engine, e.g., libtorch, tensorrt.

3. simulate mocap data
`./publisher -c g1_eman`

4. check mocap data if available
`./subscriber_class -c g1_eman`