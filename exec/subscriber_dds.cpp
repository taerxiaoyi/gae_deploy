#include <iostream>
#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "dds/dds.h"
#include "tasks/utils/mocap/MocapUEG1Msg.h"
#include "utility/tools.h"
#define LOG_USE_COLOR 1
#define LOG_USE_PREFIX 1
#include "utility/logger.h"

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

int main(int argc, char** argv) {
    cxxopts::Options options("check_G1Robot_input", "Check G1 robot input and visualize using Mujoco viewer");
    options.add_options()
        ("c,config", "Config name (e.g., g1_eman)", cxxopts::value<std::string>())
        ("h,help", "Print usage");

    auto result = options.parse(argc, argv);
    if (result.count("help") || !result.count("config")) {
        std::cout << options.help() << std::endl;
        return 0;
    }
    std::string config_name = result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);

    // 先创建 participant QoS
    dds_qos_t* pqos = dds_create_qos();

    // 创建 participant
    dds_entity_t participant = dds_create_participant(cfg->mocap_domain_id, pqos, nullptr);
    dds_delete_qos(pqos);
    if (participant < 0) {
        std::cerr << "Failed to create participant\n";
        return -1;
    }

    dds_entity_t topic = dds_create_topic(
        participant,
        &MocapUEG1Data_MocapUEG1Msg_desc,          
        cfg->mocap_ue5_topic.c_str(),
        nullptr, nullptr);
    if (topic < 0) {
        std::cerr << "Failed to create topic\n";
        return -1;
    }

    constexpr int MAX_SAMPLES = 50;

    // 创建并配置 QoS
    dds_qos_t* sub_qos = dds_create_qos();
    dds_qset_history(sub_qos, DDS_HISTORY_KEEP_LAST, MAX_SAMPLES);
    dds_qset_resource_limits(sub_qos, MAX_SAMPLES, DDS_LENGTH_UNLIMITED, DDS_LENGTH_UNLIMITED);

    // 使用 QoS 创建 reader
    dds_entity_t reader = dds_create_reader(participant, topic, sub_qos, nullptr);
    dds_delete_qos(sub_qos);  // 用完立即释放
    if (reader < 0) {
        std::cerr << "Failed to create reader\n";
        return -1;
    }

    FRC_INFO("[Subscriber] 等待 Publisher 匹配...\n");
    dds_set_status_mask(reader, DDS_SUBSCRIPTION_MATCHED_STATUS);

    while (true) {
        uint32_t status = 0;
        dds_get_status_changes(reader, &status);

        if (status & DDS_SUBSCRIPTION_MATCHED_STATUS) {
            FRC_INFO("Publisher 已匹配上\n");
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    while (true) {
        MocapUEG1Data_MocapUEG1Msg samples[1];
        void* samples_void[1] = { samples };
        dds_sample_info_t infos[1];

        int ret = dds_read(reader, samples_void, infos, 1, 1);
        if (ret > 0 && infos[0].valid_data) {
            const MocapUEG1Data_MocapUEG1Msg& msg = samples[0];
            FRC_INFO("====== [Subscriber] Got MocapUEG1Data_MocapUEG1Msg ======\n");
            std::cout << "fps: ";
            std::cout << msg.fps << std::endl;

            std::cout << "timestamp: ";
            std::cout << msg.timestamp << std::endl;

            std::cout << "rot (4): [";
            for (int i = 0; i < 4; ++i) std::cout << msg.rot[i] << (i < 3 ? ", " : "]\n");

            std::cout << "xyz (45): [";
            for (int i = 0; i < 20; ++i) std::cout << msg.xyz[i] << (i < 19 ? ", " : "]\n");

            std::cout << "========================================\n";
        }
        dds_sleepfor(DDS_MSECS(50));
    }
    dds_delete(participant);
    return 0;
}

