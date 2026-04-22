#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "tasks/utils/mocap/MocapUEHandMsg.h"
#include "custom/robot/channel/channel_publisher.hpp"

namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

int main(int argc, char** argv)
{
    cxxopts::Options options("publisher_dds", "publish simulated UE hand pose");
    tools::addCommonRobotOptions(options);
    options.add_options("program")
      ("topic", "dds topic : ue or web", cxxopts::value<std::string>()->default_value("ue"));

    auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;

    if (!result.count("config")) {
        FRC_INFO("[Main]\n" << options.help());
        return 0;
    }

    std::string config_name = result["config"].as<std::string>();
    std::string topic = result["topic"].as<std::string>();
    cfg = tools::loadConfig(config_name);
    std::string dds_topic;
    if (topic == "ue") dds_topic = cfg->mocap_ue5_hands_topic;
#ifdef USE_WEBCTRL
    else if (topic == "web") dds_topic = cfg->mocap_ue5_hands_web_topic;
#endif
    else {
        FRC_INFO("[Main] Invalid topic type: " << topic << "\n");
        return -1;
    }

    FRC_INFO("[Main] Starting...\n");

    // DDS Init
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);

    custom::ChannelPublisher<WR_GAE_MocapUEHand_Msg>
        pub(dds_topic, &WR_GAE_MocapUEHand_Msg_desc);
    pub.InitChannel();

    //--------------------------------------------------
    // 构造 Hand 消息（全部为 0）
    //--------------------------------------------------
    WR_GAE_MocapUEHand_Msg msg = {0};

    // 键盘输入
    std::cout << "Input handid: ";
    std::cin >> msg.handid;

    std::cout << "Input dof: ";
    std::cin >> msg.dof;

    std::cout << "Input enable (0/1): ";
    std::cin >> msg.enable;

    // 键盘输入 joints 数据值
    float joint_val;
    std::cout << "Input joints value: ";
    std::cin >> joint_val;

    // 将输入值赋给所有 joints
    for (int i = 0; i < 60; i++)
        msg.joints[i] = joint_val;

    //--------------------------------------------------
    // 循环发送
    //--------------------------------------------------
    int64_t frame = 0;

    while (true)
    {
        frame++;
        msg.timestamp = frame;
        FRC_INFO("[Main] Sending " << topic << " MocapHand frame " << frame << "\n");
        pub.Write(msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    FRC_INFO("[Main] Done");
    return 0;
}