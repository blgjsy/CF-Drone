// 环回传输：两端各一个端点，A 写的内容从 B 读出来（字节流，不保留帧边界）。
// 用于在没有 ESP32 硬件时验证编解码、重发、去重整套逻辑。
#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

#include "transport.h"

namespace el {

class LoopbackTransport : public Transport {
public:
    LoopbackTransport() = default;
    ~LoopbackTransport() override;

    // 把两个端点接成一条双向链路
    static void pair(LoopbackTransport* a, LoopbackTransport* b);

    void setName(const std::string& name) { name_ = name; }

    bool write(const uint8_t* data, std::size_t len) override;
    int read(uint8_t* data, std::size_t cap, int timeoutMs) override;
    void close() override;
    const char* name() const override { return name_.c_str(); }
    bool isOpen() const override { return open_; }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<uint8_t> inbox_;
    LoopbackTransport* peer_ = nullptr;
    bool open_ = true;
    std::string name_ = "loopback";
};

}  // namespace el
