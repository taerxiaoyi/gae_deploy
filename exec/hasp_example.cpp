#include <iostream>
#include <thread>
#include <chrono>
#include "hasp_watcher.h"

int main() {
    // 获取单例实例
    auto& watcher = HaspWatcher::instance();

    if (!watcher.start()) {
        std::cerr << "Failed to start HaspWatcher.\n";
        return 1;
    }

    std::cout << "Running main program...\n";

    // 模拟主业务循环
    for (int i = 0; i < 100; i++) {
        std::this_thread::sleep_for(std::chrono::seconds(2));

        if (!watcher.isLicenseValid()) {
            std::cout << "⏸ 加密狗丢失：暂停业务逻辑...\n";

            // 可选择暂停逻辑，比如 sleep 或等待恢复
            while (!watcher.isLicenseValid()) {
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
            std::cout << "✅ 加密狗恢复：继续运行。\n";
        } 
        std::cout << "正常运行中... (tick " << i << ")\n";
    }

    watcher.stop();
    return 0;
}

