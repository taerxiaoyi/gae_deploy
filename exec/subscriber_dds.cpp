#include <iostream>
#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "dds/dds.h"
#include "tasks/utils/mocap/G1TeleopobsMsg.h"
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

    // ✅ 方法 A：绑定网卡名称（如 wlan0 / wlxxx）
    dds_qset_prop(pqos, "dds.transport.udp4.interface", "wlxd484095275f6");

    // ✅ 方法 B：绑定具体 IP（更稳）
    // dds_qset_prop(pqos, "dds.transport.udp4.interface", "192.168.1.38");

    // 限制多播（仅允许发现 SPDP 阶段使用多播，其他全部走单播更安全）
    dds_qset_prop(pqos, "dds.transport.udp.allow_multicast", "spdp");

    // 创建 participant
    dds_entity_t participant = dds_create_participant(cfg->mocap_domain_id, pqos, nullptr);
    dds_delete_qos(pqos);
    if (participant < 0) {
        std::cerr << "Failed to create participant\n";
        return -1;
    }

    dds_entity_t topic = dds_create_topic(
        participant,
        &G1TeleopobsMsg_desc,          
        "G1TeleopobsTopic",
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
            FRC_INFO("✅ Publisher 已匹配上\n");
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    while (true) {
        G1TeleopobsMsg samples[1];
        void* samples_void[1] = { samples };
        dds_sample_info_t infos[1];

        int ret = dds_take(reader, samples_void, infos, 1, 1);
        if (ret > 0 && infos[0].valid_data) {
            const G1TeleopobsMsg& msg = samples[0];
            FRC_INFO("====== [Subscriber] Got G1TeleopobsMsg ======\n");

            std::cout << "Teleop Obs (9x30x3): [";
            for (int i = 0; i < 21; ++i) std::cout << msg.teleop_obs[i] << (i < 20 ? ", " : "]\n");

            std::cout << "visualization Obs (30x3): [";
            for (int i = 0; i < 21; ++i) std::cout << msg.visualization[i] << (i < 20 ? ", " : "]\n");

            std::cout << "========================================\n";
        }

        dds_sleepfor(DDS_MSECS(50));
    }


    dds_delete(participant);
    return 0;
}

