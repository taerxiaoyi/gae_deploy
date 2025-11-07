#include "utility/real/body_pos.h"

BodyPos::BodyPos(std::shared_ptr<const BaseRobotConfig> cfg)
    :cfg_(cfg)
{
    // 1. 加载模型、分配 mjData
    model_ = mj_loadXML(cfg_->xml_path.c_str(), nullptr, error, 1000);  // 替换成 G1 的 xml 路径
    if (!model_) { std::cerr << "Load model error: " << error << std::endl; }
    data_ = mj_makeData(model_); 

    DBG_INFO("[BodyPos.Const] Starting ...");
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    bodypos_publisher_ = std::make_unique<custom::ChannelPublisher<BodyPositions_Msg>>("BodyPositionsTopic", &BodyPositions_Msg_desc);
    bodypos_publisher_->InitChannel();

    // create subscriber
    lowstate_subscriber_ = std::make_unique<ChannelSubscriber<LowState_>>(cfg_->lowstate_topic);
    lowstate_subscriber_->InitChannel(
        [this](const void *message) {
        this->LowStateHgHandler(message);
        }, 1
    );
}

BodyPos::~BodyPos() {
    // 1. 停止订阅，防止回调触发已销毁对象
    if (lowstate_subscriber_) {
        lowstate_subscriber_.reset();  // 调用 unique_ptr 析构，停止内部线程
    }

    // 2. 停止发布器（可选，防止多线程写入）
    if (bodypos_publisher_) {
        bodypos_publisher_.reset();
    }

    // 3. 再释放 MuJoCo 资源
    if (data_) {
        mj_deleteData(data_);
        data_ = nullptr;
    }
    if (model_) {
        mj_deleteModel(model_);
        model_ = nullptr;
    }
}

void BodyPos::LowStateHgHandler(const void *message) {
  const LowState_& msg = *(const LowState_ *)message;

  // CRC verify
  if (msg.crc() != unitree_tools::Crc32Core((uint32_t *)&msg, (sizeof(LowState_) >> 2) - 1)) {
    FRC_ERROR("[BodyPos.LowStateHgHandler] CRC Error");
    std::exit(1);
    return;
  }
  
  low_state_ = msg;
  publisherG1Pos();
}

void BodyPos::publisherG1Pos() {
  LowState_ state = low_state_;
    try{
      // 2. 设置mjData
      // 设置机器人的世界坐标
      for (int i = 0; i < 3; i++) {
          data_->qpos[i] = 0;
          // FRC_INFO("data_->qpos[" << i << "]: " << data_->qpos[i]);
      }
      // 设置 IMU 的四元数 (qpos[3:7])
      for (int i = 3; i < 7; i++) {
          data_->qpos[i] = state.imu_state().quaternion()[i-3];
          // FRC_INFO("data_->qpos[" << i << "]: " << data_->qpos[i]);
      }
      // 假设机器人有 N 个自由度, 29
      for (int i = 7; i < model_->nq; i++) {
          data_->qpos[i] = state.motor_state()[i-7].q(); 
          // FRC_INFO("data_->qpos[" << i << "]: " << data_->qpos[i]);
      }
      // FRC_INFO("model_->nq: " << model_->nq);  //36

      // 3. 前向运动学
      // mj_forward(model_, data_);
      // 4. 正向运动学，专注：仅计算正向运动学
      mj_kinematics(model_, data_);

      // 5.输出imu的值
      bodypoints_msg_.wxyz[0] = state.imu_state().quaternion()[0];
      bodypoints_msg_.wxyz[1] = state.imu_state().quaternion()[1];
      bodypoints_msg_.wxyz[2] = state.imu_state().quaternion()[2];
      bodypoints_msg_.wxyz[3] = state.imu_state().quaternion()[3];
      // std::cout << "IMU wxyz: " 
      //           << bodypoints_msg_.wxyz[0] << " "
      //           << bodypoints_msg_.wxyz[1] << " "
      //           << bodypoints_msg_.wxyz[2] << " "
      //           << bodypoints_msg_.wxyz[3] << std::endl;
      
      // 5.输出关节角度q的值
      for (int i = 0; i < 29; i++) {
          bodypoints_msg_.q[i] = state.motor_state()[i].q(); 
          // FRC_INFO("bodypoints_msg_.q[" << i << "]: " << bodypoints_msg_.q[i]);
      }

      // 6. 输出关节坐标xyz的值
      std::vector<float>  bodypoints_;
      for (int i = 1; i < model_->nbody; i++) {
          const char* name = mj_id2name(model_, mjOBJ_BODY, i);
          const mjtNum* pos = data_->xpos + 3*i;
          bodypoints_.push_back(static_cast<float>(pos[0] - (data_->xpos + 3)[0]));
          bodypoints_.push_back(static_cast<float>(pos[1] - (data_->xpos + 3)[1]));
          bodypoints_.push_back(static_cast<float>(pos[2] - (data_->xpos + 3)[2]));
          // std::cout << name << " : " << pos[0] << " " << pos[1] << " " << pos[2] << std::endl;
      }
      // FRC_INFO("model_->nbody: " << model_->nbody);  // 30
      // 按映射关系把 mocap 的 15 点赋值到 g1_stickman 的对应索引位置
      std::vector<int> mapping = {0, 2, 4, 6, 5, 8, 10, 12, 11, 17, 19, 22, 24, 26, 29};
      for (int i = 0; i < mapping.size(); ++i) { 
        bodypoints_msg_.xyz[3*i] =  bodypoints_[3*mapping[i]];
        bodypoints_msg_.xyz[3*i+1] =  bodypoints_[3*mapping[i] + 1];
        bodypoints_msg_.xyz[3*i+2] =  bodypoints_[3*mapping[i] + 2];
      }
      bodypoints_msg_.timestamp = static_cast<int64_t>(state.tick());
      
      // 7. 发布bodypoints_msg_
      bodypos_publisher_->Write(bodypoints_msg_);
      // bodypos_publisher_.publish(bodypoints_msg_);
    }
    catch(const std::exception& e)
    {
      FRC_ERROR("[BodyPos.publisherG1Pos] " << e.what());
      return;
    }
}