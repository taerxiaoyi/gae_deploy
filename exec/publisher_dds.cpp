#include "dds/dds.h"
#include "tasks/utils/mocap/G1TeleopobsMsg.h"  // C 接口结构体定义
#include <iostream>
#include <chrono>
#include <thread>

int main() {
    std::cout << "[Publisher] Starting...\n";

    dds_entity_t participant = dds_create_participant(1, NULL, NULL);
    if (participant < 0) {
        std::cerr << "Failed to create participant\n";
        return -1;
    }

    // 创建 Topic
    dds_entity_t topic = dds_create_topic(
        participant, &G1TeleopobsMsg_desc, "G1TeleopobsTopic", NULL, NULL);
    if (topic < 0) {
        std::cerr << "Failed to create topic\n";
        return -1;
    }

    dds_qos_t* pub_qos = dds_create_qos();
    dds_qset_history(pub_qos, DDS_HISTORY_KEEP_LAST, 20);  // 缓存最近 32 条


    // 创建 Writer
    dds_entity_t writer = dds_create_writer(participant, topic, pub_qos, NULL);
    dds_delete_qos(pub_qos);
    if (writer < 0) {
        std::cerr << "Failed to create writer\n";
        return -1;
    }

    // 等待读者
    // dds_set_status_mask(writer, DDS_PUBLICATION_MATCHED_STATUS);
    // uint32_t status = 0;
    // while (!(status & DDS_PUBLICATION_MATCHED_STATUS)) {
    //     dds_get_status_changes(writer, &status);
    //     std::this_thread::sleep_for(std::chrono::milliseconds(50));
    // }

    // 构造消息
    G1TeleopobsMsg msg = {0};
    for (int i = 0; i < 810; ++i) {
        msg.teleop_obs[i] = 0.1f * i;
    }

    for (int i = 0; i < 90; ++i) {
        msg.visualization[i] = 0.1f * i;
    }

    int j = 0;
    while (true)
    {   
        j++;
        std::cout << "[Publisher] Sending G1TeleopobsMsg frame " << j << "\n";
        if (dds_write(writer, &msg) < 0) {
            std::cerr << "Failed to write data\n";
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    dds_delete(participant);
    std::cout << "[Publisher] Done.\n";
    return 0;
}
