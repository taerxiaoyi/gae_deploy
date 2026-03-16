// inference_engine/PolicyInferenceEngineFactory.h
#pragma once

#include "inference_engine/BasePolicyInferenceEngine.h"
#ifdef USE_TORCH
#include "inference_engine/libtorch/LibTorchInferenceEngine.h"
#endif
#ifdef USE_OPENVINO
#include "inference_engine/openvino/OpenVINOInferenceEngine.h"
#endif
#ifdef USE_TENSORRT
#include "inference_engine/tensorrt/TensorRTInferenceEngine.h"
#endif
#include <memory>
#include <string>
#include <stdexcept>
#include "utility/tools.h"

class PolicyInferenceEngineFactory {
public:
    static std::shared_ptr<BasePolicyInferenceEngine> create(
        const std::string& backend,  
        std::shared_ptr<const BaseRobotConfig> cfg,
        std::shared_ptr<const BaseTaskCfg> task_cfg, 
        const std::string& device,
        const std::string& precision = "fp32"
    ) {
#ifdef USE_TORCH
        if (backend == "libtorch") {
            return std::make_shared<LibTorchInferenceEngine>(cfg, task_cfg, device, precision);
        }
#endif       
#ifdef USE_OPENVINO
        if (backend == "openvino") {
            return std::make_shared<OpenVINOInferenceEngine>(cfg, task_cfg, device, precision);
        }
#endif
#ifdef USE_TENSORRT
        if (backend == "tensorrt") {
            return std::make_shared<TensorRTInferenceEngine>(cfg, task_cfg, device, precision);
        }
#endif
        FRC_ERROR("[PolicyInferenceEngineFactory.create] Unsupported inference backend type: " << backend);
        throw std::runtime_error("No suitable inference engine available");
    }
};
