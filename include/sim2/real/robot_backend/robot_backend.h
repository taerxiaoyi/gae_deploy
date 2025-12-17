#pragma once

// #if defined(USE_UNITREEG1)
#include "sim2/real/robot_backend/unitree_g1/unitree_g1_backend.h"
using RobotBackend = UnitreeG1Backend;

// #elif defined(USE_WLROBOTO1)
// #include "inference_engine/tensorrt/TensorRT10InferenceEngine.h"
// using TensorRTInferenceEngine = TensorRT10InferenceEngine;

// #else
// #error "No valid Robot Backend defined (USE_UNITREEG1 / USE_WLROBOTO1)"
// #endif

