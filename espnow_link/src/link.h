// 链路层：发请求 → 等回执 → 同 ID 重发（最多 attempts 次）→ 收帧解析
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include "protocol.h"
#include "transport.h"

namespace el {

class Link {
public:
    struct Reply {
        bool ok = false;
        uint16_t requestId = 0;
        uint8_t typeCode = 0;
        uint8_t result = 0;
        std::vector<uint8_t> body;
        int attempts = 0;       // 实际发了几次（1..attempts 上限）
        double elapsedMs = 0.0; // 从第一次发起到拿到回执
        std::string error;
    };

    struct Stats {
        uint64_t tx = 0;
        uint64_t rx = 0;
        uint64_t retries = 0;
        uint64_t timeouts = 0;
        uint64_t badFrames = 0;
        uint64_t droppedBytes = 0;
        uint64_t unsolicited = 0;
    };

    using FrameHandler = std::function<void(const Frame&)>;

    Link(Codec& codec, Transport* transport);
    ~Link();

    Link(const Link&) = delete;
    Link& operator=(const Link&) = delete;

    void start();
    void stop();

    // 发送一个请求并等待同 ID 回执。attempts 为总发送次数（草稿要求最多 3 次）。
    Reply request(uint8_t typeCode, const std::vector<uint8_t>& body = std::vector<uint8_t>(),
                  int attempts = 3, int timeoutMs = 300);

    // 处理「非本次等待」的帧（无人机主动上报等）
    void setFrameHandler(FrameHandler handler);

    Stats stats() const;
    const RequestIdPool& idPool() const { return ids_; }

private:
    void readerLoop();

    Codec& codec_;
    Transport* transport_;
    std::thread reader_;
    std::atomic<bool> running_{false};

    mutable std::mutex mutex_;
    std::condition_variable cv_;
    // 正在等回执的 (请求 ID → 期望的类型码)：同 ID 的分片帧（0x41）不会被误当成回执
    std::map<uint16_t, uint8_t> waiting_;
    std::map<uint16_t, Frame> inbox_;
    FrameHandler handler_;
    Stats stats_;
    RequestIdPool ids_;
};

}  // namespace el
