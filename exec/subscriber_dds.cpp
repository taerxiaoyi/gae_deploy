#include "dds/dds.h"
#include "tasks/utils/mocap/G1TeleopobsMsg.h"  // IDL 生成的结构体定义
#include <iostream>
#include <chrono>
#include <thread>

int main() {
    dds_entity_t participant = dds_create_participant(1, nullptr, nullptr);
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

    std::cout << "[Subscriber] 等待 Publisher 匹配...\n";
    dds_set_status_mask(reader, DDS_SUBSCRIPTION_MATCHED_STATUS);

    while (true) {
        uint32_t status = 0;
        dds_get_status_changes(reader, &status);

        if (status & DDS_SUBSCRIPTION_MATCHED_STATUS) {
            std::cout << "✅ Publisher 已匹配上\n";
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }


    // G1TeleopobsMsg samples[MAX_SAMPLES];
    // void* samples_void[MAX_SAMPLES];
    // dds_sample_info_t infos[MAX_SAMPLES];

    // for (int i = 0; i < MAX_SAMPLES; ++i)
    //     samples_void[i] = &samples[i];

    // while (true) {
    //     int ret = dds_read(reader, samples_void, infos, MAX_SAMPLES, MAX_SAMPLES);
    //     if (ret > 0) {
    //         std::cout << "📥 本轮收到了 " << ret << " 条消息\n";
    //         for (int i = 0; i < ret; ++i) {
    //             if (!infos[i].valid_data) continue;
    //             const G1TeleopobsMsg& msg = samples[i];
    //             std::cout << "  - Msg[" << i << "] FPS: " << msg.fps << "\n";
    //             std::cout << "Root Rot: [";
    //             for (int i = 0; i < 4; ++i) std::cout << msg.root_rot[i] << (i < 3 ? ", " : "]\n");

    //             std::cout << "Teleop: " << static_cast<int>(msg.teleop) << "\n";

    //             std::cout << "Teleop Obs (9x30x3): [";
    //             for (int i = 0; i < 21; ++i) std::cout << msg.teleop_obs[i] << (i < 20 ? ", " : "]\n");
    //         }
    //     } else {
    //         std::cout << "（暂无新消息）\n";
    //     }

    //     dds_sleepfor(DDS_MSECS(1000));
    //     // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // }

    // dds_delete(participant);
    // return 0;

    while (true) {
        G1TeleopobsMsg samples[1];
        void* samples_void[1] = { samples };
        dds_sample_info_t infos[1];

        int ret = dds_take(reader, samples_void, infos, 1, 1);
        if (ret > 0 && infos[0].valid_data) {
            const G1TeleopobsMsg& msg = samples[0];
            std::cout << "====== [Subscriber] Got G1TeleopobsMsg ======\n";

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


