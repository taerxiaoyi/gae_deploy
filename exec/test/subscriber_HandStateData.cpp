#include <chrono>
#include <thread>
#include <iomanip>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "utility/logger.h"
#include "tasks/utils/mocap/MocapUEHandData.h" 
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

void printHandsState(const MocapUEHandData_Msg& msg) {
    FRC_INFO("========== Hand State ==========");
    std::ostringstream oss;
    oss << "Hand Pos: ";
    for (float v : msg.joints) oss << v << " ";
    FRC_INFO(oss.str());
    FRC_INFO("==================================");
}

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber_hand_class", "Subscribe Mocap Hands Data");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if (!result.count("config")) {
        FRC_INFO("[Main] \n" << options.help());
        return 0;
    }
    GlobalSettings::setLanguage(GlobalSettings::parseLanguage(result["lang"].as<std::string>()));
    
    std::string config_name = result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);
    cfg->hands_type = result["hands_type"].as<std::string>();

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelSubscriber<MocapUEHandData_Msg> sub(
        cfg->hands_state_topic,
        &MocapUEHandData_Msg_desc,
        printHandsState
    );
    sub.InitChannel();

    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

