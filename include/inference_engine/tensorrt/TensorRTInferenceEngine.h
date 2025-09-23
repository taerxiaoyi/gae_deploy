#pragma once

#if defined(USE_TRT8)
#include "inference_engine/tensorrt/TensorRT8InferenceEngine.h"
using TensorRTInferenceEngine = TensorRT8InferenceEngine;

#elif defined(USE_TRT10)
#include "inference_engine/tensorrt/TensorRT10InferenceEngine.h"
using TensorRTInferenceEngine = TensorRT10InferenceEngine;

#else
#error "No valid TensorRT version defined (USE_TRT8 / USE_TRT10)"
#endif

