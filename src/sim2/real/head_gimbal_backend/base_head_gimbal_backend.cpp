// ===== src/sim2/real/head_gimbal_backend/base_hands_backend.cpp =====
#include "sim2/real/head_gimbal_backend/base_head_gimbal_backend.h"

BaseHeadGimbalBackend::BaseHeadGimbalBackend(std::shared_ptr<const BaseRobotConfig> cfg)
  :cfg_(cfg)
{
  head_gimbal_cfg = cfg->getHeadGimbalConfig(cfg->head_gimbal_type);
}