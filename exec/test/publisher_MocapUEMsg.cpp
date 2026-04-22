#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

int main(int argc, char** argv) {
    cxxopts::Options options("publisher_dds", "publish simulated UE pose");
    tools::addCommonRobotOptions(options);
    options.add_options("program")
      ("topic", "dds topic : ue or web", cxxopts::value<std::string>()->default_value("ue"));
    
    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if (!result.count("config")) {
        FRC_INFO("[Main] \n" << options.help());
        return 0;
    }
    std::string config_name = result["config"].as<std::string>();
    std::string topic = result["topic"].as<std::string>();
    cfg = tools::loadConfig(config_name);
    std::string dds_topic;
    if (topic == "ue") dds_topic = cfg->mocap_ue5_topic;
#ifdef USE_WEBCTRL
    else if (topic == "web") dds_topic = cfg->mocap_ue5_web_topic;
#endif
    else {
        FRC_INFO("[Main] Invalid topic type: " << topic << "\n");
        return -1;
    }

    FRC_INFO("[Main] Starting...\n");
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelPublisher<WR_GAE_MocapUE_Msg> pub(dds_topic, &WR_GAE_MocapUE_Msg_desc);
    pub.InitChannel();

    // 构造消息
    WR_GAE_MocapUE_Msg msg = {0};

    // 设置基本参数
    msg.fps = 120.0f;

    // T字型姿势
    float xyz_data[45] = {
        1.79006f, -1.17634f, 0.778978f,
        1.74387f, -1.2754f, 0.640223f,
        1.71418f, -1.31985f, 0.338822f,
        1.79969f, -1.36708f, 0.0366179f,
        1.70107f, -1.38363f, 0.0361097f,
        1.82952f, -1.0601f, 0.651973f,
        1.79721f, -1.01336f, 0.351187f,
        1.84868f, -0.992858f, 0.0384556f,
        1.77077f, -0.930215f, 0.0359323f,
        1.73188f, -1.31614f, 1.05911f,
        1.72835f, -1.42757f, 0.912128f,
        1.55025f, -1.47486f, 0.910373f,
        1.80854f, -1.04793f, 1.04595f,
        1.86746f, -0.959914f, 0.894897f,
        1.80721f, -0.788316f, 0.865165f
    };
    memcpy(msg.xyz, xyz_data, sizeof(xyz_data));

    float wxyz_data[60] = {
        0.186307f, -0.0279501f, -0.0204867f, 0.98188f,
        0.0770003f, 0.0426652f, 0.073033f, 0.993437f,
        0.0156956f, 0.135075f, -0.0774154f, -0.987682f,
        0.0830229f, 0.0031132f, -0.00675835f, -0.99652f,
        0.0830229f, 0.0031132f, -0.00675835f, -0.99652f,
        0.233345f, 0.0703206f, -0.0587926f, 0.968064f,
        0.27845f, -0.0690373f, -0.0538421f, 0.956452f,
        0.331989f, -0.0157366f, -0.00670262f, 0.943128f,
        0.331989f, -0.0157366f, -0.00670262f, 0.943128f,
        0.0451505f, 0.0192665f, -0.300484f, -0.952523f,
        0.0898962f, 0.0504916f, -0.513411f, -0.851926f,
        -0.0383366f, 0.3866f, -0.522454f, -0.759021f,
        0.362836f, -0.0962167f, -0.263895f, 0.888511f,
        0.468378f, -0.304866f, -0.343134f, 0.754942f,
        0.259005f, -0.611195f, -0.286122f, 0.691008f
    };
    memcpy(msg.wxyz, wxyz_data, sizeof(wxyz_data));

    float fingers_data[15] = {
        0.0f, -0.42197f, 1.0472f, 0.28431f, -0.486756f,
        -0.546466f, -0.401154f, -0.328203f, -0.421188f,
        -1.0472f, -0.300454f, 0.486756f, 0.546466f,
        0.401154f, 0.328203f
    };
    memcpy(msg.fingers, fingers_data, sizeof(fingers_data));
    
    int frame = 0;
    while (true)
    {   
        frame++;
        msg.timestamp = frame;
        FRC_INFO("[Main] Sending " << topic << " Mocap frame " << frame << "\n");
        pub.Write(msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    FRC_INFO("[Main] Done");
    return 0;
}
