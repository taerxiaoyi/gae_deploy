// tasks/BaseTask.cpp
#include "tasks/BaseTask.h"

BaseTask::BaseTask(std::shared_ptr<const BaseRobotConfig> cfg,
                   std::shared_ptr<const BaseTaskCfg> task_cfg, 
                   const std::string& device,
                   const std::string& inference_engine_type,
                   const std::string& precision, 
                   std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr,
                   bool mocap_quat_init)
    : cfg_(cfg), 
      handsDim(cfg->getHandsConfig(cfg->hands_type).hands_num),
      task_cfg_(task_cfg),
      obDim(task_cfg->getNumObs()),
      acDim(task_cfg->getNumActions()), 
      outputAdditionalDim(task_cfg->getNumOutputAdditional()),
      mujocoStateCMDBufferPtr_(mujocoStateCMDBufferPtr),
      mocap_quat_init_(mocap_quat_init)
{
  action.setZero(acDim);
  actionPrev.setZero(acDim);
  observation.setZero(obDim);

  try {
    engine_ = PolicyInferenceEngineFactory::create(inference_engine_type,
                                                   cfg,
                                                   task_cfg,
                                                   device,
                                                   precision);
    engine_->warmUp(3);
    engine_->reset(mocap_quat_init_);
    DBG_INFO("[BaseTask.Const] Policy Inference Engine created with {" << inference_engine_type << "} backend " << "and {" << precision << "} precision!");
  } catch (const std::exception &e) {
    FRC_ERROR("[BaseTask.Const] predefine:failed_create_inference_engine" << e.what());
    std::exit(EXIT_FAILURE);
  }

  // MujocoStateCmd 初始状态：tag = 0
  if (mujocoStateCMDBufferPtr_) {
    CustomTypes::MujocoStateCmd cmd;
    cmd.tag = 0;
    cmd.root_xyz.setZero();
    cmd.root_wxyz.setZero();
    cmd.joint_pos = Eigen::VectorXf::Zero(29);
    cmd.joint_vel = Eigen::VectorXf::Zero(29);
    mujocoStateCMDBufferPtr_->SetData(cmd);
  }

  startAsyncSaver();
}

BaseTask::~BaseTask() {
  stopAsyncSaver();
}

void BaseTask::resolveSelfObservation(const CustomTypes::RobotData &raw_obs) {
  Eigen::Vector3f projected_gravity_b   = tools::quat_rotate_inverse_on_gravity(raw_obs.root_rot) * task_cfg_->self_obs_scale.at("projected_gravity_b");
  Eigen::Vector3f root_ang_vel_b        = raw_obs.root_ang_vel * task_cfg_->self_obs_scale.at("root_ang_vel_b");
  Eigen::VectorXf joint_pos             = (raw_obs.joint_pos - task_cfg_->default_angles) * task_cfg_->self_obs_scale.at("joint_pos");
  Eigen::VectorXf joint_vel             = raw_obs.joint_vel * task_cfg_->self_obs_scale.at("joint_vel");
  Eigen::VectorXf last_action_scaled    = actionPrev * task_cfg_->self_obs_scale.at("action");

  observation.segment(0, 3)                  = projected_gravity_b;
  observation.segment(3, 3)                  = root_ang_vel_b;
  observation.segment(6, acDim)              = joint_pos(cfg_->env2actor);
  observation.segment(6 + acDim, acDim)      = joint_vel(cfg_->env2actor);
  if (is_warm_up_) observation.segment(6 + 2 * acDim, acDim) = (raw_obs.joint_pos - task_cfg_->default_angles)(cfg_->env2actor) / task_cfg_->self_obs_scale.at("action");
  else observation.segment(6 + 2 * acDim, acDim) = last_action_scaled;
}

void BaseTask::resolveObservation(const CustomTypes::RobotData &raw_obs) {
  resolveSelfObservation(raw_obs);
  resolveTaskObservation(raw_obs);
}

CustomTypes::Action BaseTask::getAction(const CustomTypes::RobotData &robotData){
  // 1. parse observation
  resolveObservation(robotData);

  if (!observation.allFinite()) {
    FRC_ERROR("[BaseTask.getAction] Observation contains nan or inf! Abort.");
    std::exit(1);
  }

  // 2. get policy output
  auto output = engine_->predict(observation);
  action      = output.head(acDim);

  // 保存数据
  saveInferenceDataAsync(
          msg_file_,
          robotData,
          action);

  if (outputAdditionalDim > 0){
    auto additionalState = output.tail(outputAdditionalDim);
    processAdditionalState(additionalState);
  }
  
  // 3. clip action
  for (int i = 0; i < action.size(); ++i) {
    if (action[i] >  task_cfg_->action_clip_) action[i] = task_cfg_->action_clip_;
    if (action[i] < -task_cfg_->action_clip_) action[i] = -task_cfg_->action_clip_;
  }

  // 4. constrcut robot action
  CustomTypes::Action robotAction = CustomTypes::zeroAction(acDim, handsDim);
  robotAction.timestamp = robotData.timestamp;
  
  robotAction.motorPosition = action(cfg_->actor2env).cwiseProduct(task_cfg_->action_scale_) + task_cfg_->default_angles; 
  robotAction.motorVelocity.setZero();
  robotAction.motorTorque.setZero();
  robotAction.kP = task_cfg_->kP_;
  robotAction.kD = task_cfg_->kD_;

  robotAction.handsPosition.setZero();
  robotAction.handsVelocity.setZero();
  robotAction.handsTorque.setZero();
  robotAction.handskP = task_cfg_->hands_kP_;
  robotAction.handskD = task_cfg_->hands_kD_;

  // 5. save last action
  actionPrev = action;
  
  return robotAction;
}

CustomTypes::Action BaseTask::getActionWarmUp(const CustomTypes::RobotData &robotData){
  is_warm_up_ = true;
  CustomTypes::Action robotAction = getAction(robotData);
  is_warm_up_ = false;
  return robotAction;
}

void BaseTask::processAdditionalState(const Eigen::VectorXf& additionalState) {
  visualization_ = additionalState;
}

const Eigen::VectorXf& BaseTask::getVisualization() const{
  return visualization_;
}

void BaseTask::reset(bool mocap_quat_init){
  engine_->reset(mocap_quat_init);
}

void BaseTask::saveInferenceDataAsync(
    const MocapUE_Msg &msg,
    const CustomTypes::RobotData &robotData,
    const Eigen::VectorXf &action)
{
    const int fpsRounded = static_cast<int>(std::lround(msg.fps));

    // =====================================================
    // 1. 创建 / 切换保存文件
    //
    // timestamp == -1 的数据现在也需要保存，所以第一次收到
    // 当前 fps 的消息时就创建 ../data/<round(fps)>.jsonl。
    // =====================================================
    if (!saveFileStarted_ || currentSaveFps_ != fpsRounded)
    {
        {
            std::lock_guard<std::mutex> lock(saveMutex_);

            SavePacket packet;
            packet.type = SavePacketType::Start;
            packet.fpsRounded = fpsRounded;
            saveQueue_.push_back(std::move(packet));
        }

        saveFileStarted_ = true;
        currentSaveFps_ = fpsRounded;
        saveCv_.notify_one();
    }

    // =====================================================
    // 2. timestamp 状态切换
    //
    // 非 -1 -> -1：只触发一次 Mujoco reset
    // -1 -> 非 -1：只触发一次 tag = 0
    // =====================================================
    const bool timestampIsMinusOne = (msg.timestamp == -1);

    if (timestampIsMinusOne && !timestampNegativeActive_)
    {
        {
            std::lock_guard<std::mutex> lock(saveMutex_);

            SavePacket packet;
            packet.type = SavePacketType::MujocoResetOn;
            packet.fpsRounded = fpsRounded;
            saveQueue_.push_back(std::move(packet));
        }

        timestampNegativeActive_ = true;
        saveCv_.notify_one();
    }
    else if (!timestampIsMinusOne && timestampNegativeActive_)
    {
        {
            std::lock_guard<std::mutex> lock(saveMutex_);

            SavePacket packet;
            packet.type = SavePacketType::MujocoResetOff;
            saveQueue_.push_back(std::move(packet));
        }

        timestampNegativeActive_ = false;
        saveCv_.notify_one();
    }

    // =====================================================
    // 3. 数据维度检查
    // =====================================================
    if (robotData.joint_pos.size() < 29 ||
        robotData.joint_vel.size() < 29 ||
        action.size() < 29)
    {
        std::cerr
            << "[saveInferenceDataAsync] invalid dimension: "
            << "joint_pos=" << robotData.joint_pos.size()
            << ", joint_vel=" << robotData.joint_vel.size()
            << ", action=" << action.size()
            << std::endl;
        return;
    }

    // =====================================================
    // 4. 构造当前帧
    // timestamp == -1 的帧也正常保存
    // =====================================================
    InferenceSaveFrame frame{};
    frame.tick = msg.timestamp;

    // Mocap：15 个点，每个点 xyz[3] + wxyz[4] = 7
    // 保存顺序：point0(xyz,wxyz), point1(xyz,wxyz), ... point14
    size_t mocapIndex = 0;
    for (int i = 0; i < 15; ++i)
    {
        frame.mocap[mocapIndex++] = msg.xyz[i * 3 + 0];
        frame.mocap[mocapIndex++] = msg.xyz[i * 3 + 1];
        frame.mocap[mocapIndex++] = msg.xyz[i * 3 + 2];

        frame.mocap[mocapIndex++] = msg.wxyz[i * 4 + 0];
        frame.mocap[mocapIndex++] = msg.wxyz[i * 4 + 1];
        frame.mocap[mocapIndex++] = msg.wxyz[i * 4 + 2];
        frame.mocap[mocapIndex++] = msg.wxyz[i * 4 + 3];
    }

    if (mocapIndex != 105)
    {
        std::cerr
            << "[saveInferenceDataAsync] mocap dim error: "
            << mocapIndex << std::endl;
        return;
    }

    for (int i = 0; i < 3; ++i)
    {
        frame.root_xyz[i] = robotData.root_xyz[i];
        frame.root_ang_vel[i] = robotData.root_ang_vel[i];
    }

    for (int i = 0; i < 4; ++i)
    {
        frame.root_wxyz[i] = robotData.root_rot[i];
    }

    for (int i = 0; i < 29; ++i)
    {
        frame.joint_pos[i] = robotData.joint_pos[i];
        frame.joint_vel[i] = robotData.joint_vel[i];
        frame.action[i] = action[i];
    }

    // =====================================================
    // 5. 普通 Frame 使用 try_lock，避免磁盘保存拖慢推理线程
    // =====================================================
    std::unique_lock<std::mutex> lock(saveMutex_, std::try_to_lock);

    if (!lock.owns_lock())
    {
        ++droppedSaveFrames_;
        return;
    }

    if (saveQueue_.size() >= maxSaveQueueSize_)
    {
        ++droppedSaveFrames_;
        return;
    }

    SavePacket packet;
    packet.type = SavePacketType::Frame;
    packet.frame = std::move(frame);
    saveQueue_.push_back(std::move(packet));

    lock.unlock();
    saveCv_.notify_one();
}

bool BaseTask::loadMujocoResetCmd(
    int fpsRounded,
    CustomTypes::MujocoStateCmd &cmd)
{
    const std::string resetPath =
        "/media/mc/51a77323-8522-491a-bc12-5bbd6a64cf63/"
        "home/mc1t/Desktop/work/resources/data/model_in_out/f2/" +
        std::to_string(fpsRounded) + ".json";

    std::ifstream file(resetPath);
    if (!file.is_open())
    {
        std::cerr
            << "[loadMujocoResetCmd] Cannot open: "
            << resetPath << std::endl;
        return false;
    }

    try
    {
        nlohmann::json data;
        file >> data;
        file.close();

        if (!data.contains("g1_29dof"))
        {
            std::cerr
                << "[loadMujocoResetCmd] missing key: g1_29dof"
                << std::endl;
            return false;
        }

        const auto &g1 = data["g1_29dof"];
        if (!g1.contains("reset") ||
            !g1["reset"].is_array() ||
            g1["reset"].empty())
        {
            std::cerr
                << "[loadMujocoResetCmd] invalid or empty g1_29dof.reset"
                << std::endl;
            return false;
        }

        const auto &resetFrame = g1["reset"][0];
        constexpr size_t kExpectedResetDim = 3 + 4 + 29 + 29; // 65

        if (!resetFrame.is_array() || resetFrame.size() != kExpectedResetDim)
        {
            std::cerr
                << "[loadMujocoResetCmd] reset[0] dim = "
                << resetFrame.size()
                << ", expected " << kExpectedResetDim
                << std::endl;
            return false;
        }

        cmd.tag = 1;
        cmd.root_xyz.setZero();
        cmd.root_wxyz.setZero();
        cmd.joint_pos = Eigen::VectorXf::Zero(29);
        cmd.joint_vel = Eigen::VectorXf::Zero(29);

        size_t index = 0;

        for (int i = 0; i < 3; ++i)
            cmd.root_xyz[i] = resetFrame[index++].get<float>();

        for (int i = 0; i < 4; ++i)
            cmd.root_wxyz[i] = resetFrame[index++].get<float>();

        for (int i = 0; i < 29; ++i)
            cmd.joint_pos[i] = resetFrame[index++].get<float>();

        for (int i = 0; i < 29; ++i)
            cmd.joint_vel[i] = resetFrame[index++].get<float>();

        if (index != kExpectedResetDim)
        {
            std::cerr
                << "[loadMujocoResetCmd] internal index error: "
                << index << std::endl;
            return false;
        }

        std::cout
            << "[loadMujocoResetCmd] loaded reset[0]: "
            << resetPath << std::endl;

        return true;
    }
    catch (const std::exception &e)
    {
        std::cerr
            << "[loadMujocoResetCmd] JSON parse error: "
            << e.what() << std::endl;
        return false;
    }
}

void BaseTask::saveWorker()
{
    std::ofstream file;
    int framesSinceFlush = 0;

    try
    {
        std::filesystem::create_directories("../data");
    }
    catch (const std::exception &e)
    {
        std::cerr
            << "[saveWorker] create ../data failed: "
            << e.what() << std::endl;
        return;
    }

    while (true)
    {
        SavePacket packet;

        {
            std::unique_lock<std::mutex> lock(saveMutex_);

            saveCv_.wait(
                lock,
                [this]()
                {
                    return !saveQueue_.empty() || !saveThreadRunning_;
                });

            if (!saveThreadRunning_ && saveQueue_.empty())
                break;

            packet = std::move(saveQueue_.front());
            saveQueue_.pop_front();
        }

        // =================================================
        // START：创建 / 切换 ../data/<round(fps)>.jsonl
        // =================================================
        if (packet.type == SavePacketType::Start)
        {
            if (file.is_open())
            {
                file.flush();
                file.close();
            }

            framesSinceFlush = 0;

            const std::string filePath =
                "/media/mc/51a77323-8522-491a-bc12-5bbd6a64cf63/home/mc1t/Desktop/work/policy_deploy_dev_data/resources/data/model_in_out/f2_handled/" +
                std::to_string(packet.fpsRounded) +
                ".jsonl";

            file.open(filePath, std::ios::out | std::ios::trunc);

            if (!file.is_open())
            {
                std::cerr
                    << "[saveWorker] Cannot open file: "
                    << filePath << std::endl;
                continue;
            }

            std::cout
                << "[saveWorker] Start recording: "
                << filePath << std::endl;
            continue;
        }

        // =================================================
        // timestamp：非 -1 -> -1
        //
        // 后台加载 f2/<fps>.json 的 reset[0]，然后发送 tag=1。
        // =================================================
        if (packet.type == SavePacketType::MujocoResetOn)
        {
            CustomTypes::MujocoStateCmd cmd;

            if (loadMujocoResetCmd(packet.fpsRounded, cmd))
            {
                if (mujocoStateCMDBufferPtr_)
                {
                    mujocoStateCMDBufferPtr_->SetData(cmd);
                }

                std::cout
                    << "[saveWorker] Mujoco reset ON, tag=1, fps="
                    << packet.fpsRounded << std::endl;
            }
            else
            {
                std::cerr
                    << "[saveWorker] Mujoco reset load failed, fps="
                    << packet.fpsRounded << std::endl;
            }

            continue;
        }

        // =================================================
        // timestamp：-1 -> 非 -1
        // 只发送 tag=0。
        // =================================================
        if (packet.type == SavePacketType::MujocoResetOff)
        {
            CustomTypes::MujocoStateCmd cmd;
            cmd.tag = 0;
            cmd.root_xyz.setZero();
            cmd.root_wxyz.setZero();
            cmd.joint_pos = Eigen::VectorXf::Zero(29);
            cmd.joint_vel = Eigen::VectorXf::Zero(29);

            if (mujocoStateCMDBufferPtr_)
            {
                mujocoStateCMDBufferPtr_->SetData(cmd);
            }

            std::cout
                << "[saveWorker] Mujoco reset OFF, tag=0"
                << std::endl;
            continue;
        }

        // =================================================
        // FRAME：包括 timestamp == -1 的帧
        // =================================================
        if (packet.type == SavePacketType::Frame)
        {
            if (!file.is_open())
                continue;

            const auto &saveFrame = packet.frame;

            nlohmann::json item;
            item["tick"] = saveFrame.tick;
            item["mocap"] = saveFrame.mocap;
            item["root_xyz"] = saveFrame.root_xyz;
            item["root_wxyz"] = saveFrame.root_wxyz;
            item["root_ang_vel"] = saveFrame.root_ang_vel;
            item["joint_pos"] = saveFrame.joint_pos;
            item["joint_vel"] = saveFrame.joint_vel;
            item["action"] = saveFrame.action;

            file << item.dump() << '\n';

            ++framesSinceFlush;
            if (framesSinceFlush >= flushEveryNFrames_)
            {
                file.flush();
                framesSinceFlush = 0;
            }
        }
    }

    if (file.is_open())
    {
        file.flush();
        file.close();
    }

    std::cout
        << "[saveWorker] Exit. dropped frames = "
        << droppedSaveFrames_.load()
        << std::endl;
}

void BaseTask::startAsyncSaver()
{
    {
        std::lock_guard<std::mutex> lock(saveMutex_);

        if (saveThreadRunning_)
        {
            return;
        }

        saveThreadRunning_ = true;
    }


    saveThread_ =
        std::thread(
            &BaseTask::saveWorker,
            this);
}

void BaseTask::stopAsyncSaver()
{
    {
        std::lock_guard<std::mutex> lock(saveMutex_);
        saveThreadRunning_ = false;
    }

    saveCv_.notify_all();

    if (saveThread_.joinable())
    {
        saveThread_.join();
    }
}
