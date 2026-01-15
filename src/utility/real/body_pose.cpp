#include "utility/real/body_pose.h"
#include "tasks/utils/mocap/BodyPoseMsg.h"

BodyPose::BodyPose(std::shared_ptr<const BaseRobotConfig> cfg)
    :cfg_(cfg)
{
    // 1. 加载模型、分配 mjData
    model_ = mj_loadXML(cfg_->getXMLPath("box").c_str(), nullptr, error, 1000);  // 替换成 G1 的 xml 路径
    if (!model_) {
        FRC_ERROR("[BodyPose.Const] predefine:load_xml_model_error" << error << "/n");
    }
    data_ = mj_makeData(model_); 
    last_time_ = std::chrono::steady_clock::now();

    DBG_INFO("[BodyPose.Const] Bodypose Publisher Starting ...");
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    bodypose_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_BodyPose_Msg>>(cfg->body_pose_topic, &WR_GAE_BodyPose_Msg_desc);
    bodypose_publisher_->InitChannel();

    // create subscriber
    lowstate_subscriber_ = std::make_unique<ChannelSubscriber<LowState_>>(cfg_->lowstate_topic);
    lowstate_subscriber_->InitChannel(
        [this](const void *message) {
          auto now = std::chrono::steady_clock::now();
          double elapsed = std::chrono::duration<double>(now - last_time_).count();
          if (elapsed >= 1.0 / target_fps_) {
              last_time_ = now;
              this->LowStateHgHandler(message);
          }
        }, 1
    );
}

BodyPose::~BodyPose() {
    // 1. 停止订阅，防止回调触发已销毁对象
    if (lowstate_subscriber_) {
        lowstate_subscriber_.reset();  // 调用 unique_ptr 析构，停止内部线程
    }

    // 2. 停止发布器（可选，防止多线程写入）
    if (bodypose_publisher_) {
        bodypose_publisher_.reset();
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

void BodyPose::LowStateHgHandler(const void *message) {
  const LowState_& msg = *(const LowState_ *)message;

  // CRC verify
  if (msg.crc() != unitree_tools::Crc32Core((uint32_t *)&msg, (sizeof(LowState_) >> 2) - 1)) {
    FRC_ERROR("[BodyPose.LowStateHgHandler] predefine:lowstate_crc_error");
    std::exit(1);
    return;
  }
  
  low_state_ = msg;
  publisherPose();
}

void BodyPose::publisherPose() {
  LowState_ state = low_state_;
    try{
      // 2. 设置mjData
      // 设置机器人的世界坐标
      for (int i = 0; i < 3; i++) { data_->qpos[i] = 0; }
      // 设置 IMU 的四元数 (qpos[3:7])
      for (int i = 3; i < 7; i++) { data_->qpos[i] = state.imu_state().quaternion()[i-3]; }
      // 假设机器人有 N 个自由度, 29
      for (int i = 7; i < model_->nq; i++) { data_->qpos[i] = state.motor_state()[i-7].q();  }
      // FRC_INFO("model_->nq: " << model_->nq);  //36

      // 3. 前向运动学
      // mj_forward(model_, data_);
      // 4. 正向运动学，专注：仅计算正向运动学
      mj_kinematics(model_, data_);

      WR_GAE_BodyPose_Msg bodypose_msg_;
      // 5.输出imu的值
      bodypose_msg_.wxyz[0] = state.imu_state().quaternion()[0];
      bodypose_msg_.wxyz[1] = state.imu_state().quaternion()[1];
      bodypose_msg_.wxyz[2] = state.imu_state().quaternion()[2];
      bodypose_msg_.wxyz[3] = state.imu_state().quaternion()[3];

      // 5.输出关节角度q的值
      for (int i = 0; i < 29; i++) {bodypose_msg_.q[i] = state.motor_state()[i].q(); }

      // 6. 输出关节坐标xyz的值
      std::vector<float>  bodypose_;
      for (int i = 1; i < model_->nbody; i++) {
          const char* name = mj_id2name(model_, mjOBJ_BODY, i);
          mjtNum* pos = data_->xpos + 3*i;
          bodypose_.push_back(static_cast<float>(pos[0] - (data_->xpos + 3)[0]));
          bodypose_.push_back(static_cast<float>(pos[1] - (data_->xpos + 3)[1]));
          bodypose_.push_back(static_cast<float>(pos[2] - (data_->xpos + 3)[2]));
      }
      // FRC_INFO("model_->nbody: " << model_->nbody);  // 30

      // 按映射关系把 mocap 的 15 点赋值到 g1_stickman 的对应索引位置
      std::vector<int> mapping = {0, 2, 4, 6, 5, 8, 10, 12, 11, 17, 19, 22, 24, 26, 29};
      for (int i = 0; i < mapping.size(); ++i) { 
        bodypose_msg_.xyz[3*i] =  bodypose_[3*mapping[i]];
        bodypose_msg_.xyz[3*i+1] =  bodypose_[3*mapping[i] + 1];
        bodypose_msg_.xyz[3*i+2] =  bodypose_[3*mapping[i] + 2];
      }
      bodypose_msg_.timestamp = static_cast<int64_t>(state.tick());
      bodypose_msg_.fps = target_fps_;
      
      // 7. 发布bodypoints_msg_
      bodypose_publisher_->Write(bodypose_msg_);
    }
    catch(const std::exception& e)
    {
      FRC_ERROR("[BodyPose.publisherPose] " << e.what());
      return;
    }
}