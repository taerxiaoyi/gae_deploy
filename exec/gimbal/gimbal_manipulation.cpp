#include <chrono>
#include <thread>
#include <iomanip>
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> config = nullptr;
int main(int argc, char** argv) {
    ProgramOptions opts;
    std::string exec_name = tools::getExecFileName(argv);
    cxxopts::Options options(exec_name, "Gimbal manipulation");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    
    config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    auto head_gimbal_config = config->getHeadGimbalConfig(config->head_gimbal_type);

    custom::ChannelFactory::Instance()->Init(config->domain_id);
    custom::ChannelPublisher<MocapUEHeadGimbalData_Msg> pub(head_gimbal_config.head_gimbal_cmd_topic, &MocapUEHeadGimbalData_Msg_desc);
    pub.InitChannel();

    MocapMsgSubscriber subscriber(config, false, false, false, true);

    while (true) {
        MocapUEHeadGimbalData_Msg msg = subscriber.subscribeHeadGimbal();
        std::cout << "======= Mocap Head Gimbal Received =======" << std::endl;
        std::cout << "Mocap Head Gimbal Value: [";
        for (int i = 0; i < 3; ++i) std::cout << msg.op_value[i] << (i<  2 ? ", " : "]\n");
        pub.Write(msg);
        dds_sleepfor(DDS_MSECS(20)); 
    }
}

