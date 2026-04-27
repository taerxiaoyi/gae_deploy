#include <chrono>
#include <thread>
#include "utility/tools.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

// G1
float g1_xyz_data[45] = {
    1.02298, 0.80948, 0.786846, 
    1.06998, 0.917021, 0.654847, 
    1.13569, 0.951524, 0.357873, 
    1.07491, 0.991933, 0.0487735, 
    1.17434, 0.981493, 0.0466865, 
    1.01047, 0.692784, 0.654847, 
    1.041, 0.651083, 0.353134, 
    0.951635, 0.642906, 0.0484755, 
    1.03892, 0.594157, 0.0463877, 
    1.06375, 0.943164, 1.07556, 
    1.07853, 1.02886, 0.912864, 
    1.17226, 1.05353, 0.756126, 
    1.00161, 0.670537, 1.07535, 
    0.972889, 0.586575, 0.913614, 
    1.04763, 0.530201, 0.754881
};

float g1_wxyz_data[60] = {
    0.989362, -0.00868413, -0.0665722, -0.129053, 
    0.992699, 0.0536717, -0.107972, -0.00306497, 
    0.993286, 0.0640861, 0.096311, 0.000421302, 
    0.998126, 0.0300596, 0.0088715, -0.0525628, 
    0.998126, 0.0300596, 0.0088715, -0.0525628, 
    0.979784, -0.0546917, -0.062329, -0.182066, 
    0.972325, -0.0393408, 0.137208, -0.184961, 
    0.96735, -0.0259717, 0.0175437, -0.2515, 
    0.96735, -0.0259717, 0.0175437, -0.2515, 
    0.943083, 0.236345, 0.0625867, -0.225431, 
    0.801692, 0.353687, 0.460809, -0.140891, 
    0.795948, 0.41109, 0.414694, -0.159686, 
    0.966385, -0.216168, 0.134195, 0.0369126, 
    0.810364, -0.253279, 0.528237, -0.0112606, 
    0.814679, -0.259384, 0.50917, -0.0988101
};

// O1
float o1_xyz_data[45] = {
    1.03657, 0.805815, 0.688284, 
    1.07023, 0.921232, 0.659733, 
    1.14051, 0.954419, 0.358824, 
    1.07789, 0.997152, 0.0308578, 
    1.1678, 0.989436, 0.0119507, 
    1.00857, 0.688895, 0.659733, 
    1.04139, 0.638962, 0.354747, 
    0.950804, 0.637359, 0.0305549, 
    1.02898, 0.592309, 0.0116153, 
    1.06981, 0.954709, 1.07032, 
    1.08371, 1.03527, 0.917373, 
    1.18972, 1.06316, 0.740094, 
    1.00186, 0.657217, 1.07007, 
    0.974864, 0.578288, 0.918032, 
    1.0594, 0.514526, 0.738497
};

float o1_wxyz_data[60] = {
    0.990303, -0.00661399, -0.0507015, -0.129176, 
    0.987656, 0.0543155, -0.146689, -0.00824712, 
    0.991619, 0.0634106, 0.112458, -0.00495249, 
    0.998083, 0.031951, -0.00734421, -0.0525011, 
    0.998083, 0.031951, -0.00734421, -0.0525011, 
    0.961965, -0.0733456, -0.103417, -0.241968, 
    0.957345, -0.0313576, 0.148818, -0.245683, 
    0.96729, -0.0326767, 0.0026542, -0.251545, 
    0.96729, -0.0326767, 0.0026542, -0.251545, 
    0.942232, 0.251944, 0.055814, -0.213561, 
    0.776818, 0.346556, 0.515325, -0.104363, 
    0.792153, 0.40553, 0.435462, -0.135691, 
    0.963287, -0.233111, 0.130639, 0.0258906, 
    0.7773, -0.236167, 0.581565, -0.0425724, 
    0.80389, -0.247324, 0.527387, -0.120229
};

// K2
float k2_xyz_data[45] = {
    0.988328, -1.82187, 0.943815, 
    1.01071, -1.70641, 0.894076, 
    1.06603, -1.64056, 0.440151, 
    1.01889, -1.6008, 0.0368391, 
    1.13486, -1.5987, 0.00911241, 
    0.976046, -1.93884, 0.894076, 
    0.994335, -2.00813, 0.437669, 
    0.919761, -2.02227, 0.0367912, 
    1.0262, -2.06834, 0.00903525, 
    0.987808, -1.60466, 1.34646, 
    0.995398, -1.44972, 1.05624, 
    1.11739, -1.40251, 0.847483, 
    0.943471, -2.03473, 1.34646, 
    0.910815, -2.18962, 1.05796, 
    1.02171, -2.25413, 0.847647
};

float k2_wxyz_data[60] = {
    0.995957, -0.00378179, -0.0509865, -0.0738594, 
    0.994364, 0.0684647, -0.0636525, 0.0500043, 
    0.995483, 0.0521141, 0.0550405, 0.0571737, 
    0.99945, 0.0292587, -0.0156085, -0.000591866, 
    0.99945, 0.0292587, -0.0156085, -0.000591866, 
    0.978164, -0.0699628, -0.0340199, -0.192725, 
    0.975012, -0.0356326, 0.0863665, -0.201551, 
    0.980165, -0.0317518, -0.0095687, -0.195388, 
    0.980165, -0.0317518, -0.0095687, -0.195388, 
    0.955249, 0.242887, 0.0401248, -0.163998, 
    0.911235, 0.162571, -0.244568, -0.288805, 
    0.882179, 0.194229, -0.266399, -0.336255, 
    0.963167, -0.237748, 0.0850503, 0.0924696, 
    0.933372, -0.176989, -0.227296, 0.214075, 
    0.927632, -0.241369, -0.238908, 0.155444
};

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

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelPublisher<WR_GAE_MocapUE_Msg> pub(dds_topic, &WR_GAE_MocapUE_Msg_desc);
    pub.InitChannel();

    // construct msg
    WR_GAE_MocapUE_Msg msg = {0};
    msg.fps = 120.0f;
    // UE default stand pose 
    if(cfg->robot_name == "unitree_g1"){
	    FRC_HIGHLIGHT("[Main] Use G1 pose");
        memcpy(msg.xyz, g1_xyz_data, sizeof(g1_xyz_data));
        memcpy(msg.wxyz, g1_wxyz_data, sizeof(g1_wxyz_data));
    } else if (cfg->robot_name == "wlrobot_o1"){
        FRC_HIGHLIGHT("[Main] Use O1 pose");
	    memcpy(msg.xyz, o1_xyz_data, sizeof(o1_xyz_data));
        memcpy(msg.wxyz, o1_wxyz_data, sizeof(o1_wxyz_data));
    } else if (cfg->robot_name == "kepler_k2"){
        FRC_HIGHLIGHT("[Main] Use K2 pose");
	    memcpy(msg.xyz, k2_xyz_data, sizeof(k2_xyz_data));
        memcpy(msg.wxyz, k2_wxyz_data, sizeof(k2_wxyz_data));
    } else {
    	FRC_ERROR("[ERROR] Unknown robot: " << cfg->robot_name);
    	return -1;   
    }
    
    float fingers_data[15] = {0};
    memcpy(msg.fingers, fingers_data, sizeof(fingers_data));

    FRC_INFO("[Main] Starting...");
    int frame = 0;
    while (true)
    {   
        msg.timestamp = frame;
        if(frame % 100 == 0) FRC_INFO("[Main] Sending " << topic << " Mocap frame " << frame);
        pub.Write(msg);
        frame++;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    FRC_INFO("[Main] Done");
    return 0;
}
