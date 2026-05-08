#include <chrono>
#include <thread>
#include <iomanip>
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "hardware/common_gamepad.h"
#include "tasks/utils/mocap/RobotToUEData.h"
#include "hardware/common_gamepad_wireless_codec.h"
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;
CommonGamepad gamepad_;

void printCommonPad(const RobotToUEData_Msg& msg) {
    bool ok = common_gamepad_wireless::unpackWirelessRemoteToCommonGamepad(msg.wireless_remote, gamepad_);
    FRC_INFO("[printCommonPad] ========== Gamepad ==========");

    FRC_INFO("Axis  lx:" << gamepad_.lx
                << " ly:" << gamepad_.ly
                << " rx:" << gamepad_.rx
                << " ry:" << gamepad_.ry
                << " lt:" << gamepad_.lt
                << " rt:" << gamepad_.rt);

    FRC_INFO("Buttons A:" << gamepad_.A.pressed
                << " B:" << gamepad_.B.pressed
                << " X:" << gamepad_.X.pressed
                << " Y:" << gamepad_.Y.pressed
                << " LB:" << gamepad_.LB.pressed
                << " RB:" << gamepad_.RB.pressed
                << " LT:" << gamepad_.LT.pressed
                << " RT:" << gamepad_.RT.pressed
                << " start:" << gamepad_.start.pressed
                << " back:" << gamepad_.back.pressed
                << " select:" << gamepad_.select.pressed
                << " up:" << gamepad_.up.pressed
                << " down:" << gamepad_.down.pressed
                << " left:" << gamepad_.left.pressed
                << " right:" << gamepad_.right.pressed);

    FRC_INFO("Custom Buttons emergency_btn:" << gamepad_.emergency_btn.pressed
                << " moveto_default_pos_btn:" << gamepad_.moveto_default_pos_btn.pressed
                << " start_policy_btn:" << gamepad_.start_policy_btn.pressed
                << " hold_position_mode_btn:" << gamepad_.hold_position_mode_btn.pressed
                << " cmd_reset_btn:" << gamepad_.cmd_reset_btn.pressed);

    FRC_INFO("[printCommonPad] ==========================================");
}

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber_class", "Subscribe Mocap Data");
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

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelSubscriber<RobotToUEData_Msg> sub(
        cfg->robot_ue5_topic,
        &RobotToUEData_Msg_desc,
        printCommonPad
    );
    sub.InitChannel();

    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

