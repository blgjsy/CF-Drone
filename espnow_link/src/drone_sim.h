// 无人机侧模拟器：在 PC 上扮演 ESP32 主控的一端，用来在没有硬件时验证
// 「请求 → 回执 → 同 ID 重发 → 重复请求返回同一回执」整套行为。
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "params.h"
#include "protocol.h"
#include "telemetry.h"
#include "transport.h"

namespace el {

class DroneSim {
public:
    struct Stats {
        uint64_t requests = 0;
        uint64_t replies = 0;
        uint64_t duplicates = 0;
        uint64_t dropped = 0;  // 主动丢弃（模拟丢包）
        uint64_t badFrames = 0;
        uint64_t unsupported = 0;
    };

    DroneSim(Codec& codec, Transport* transport);
    ~DroneSim();

    void start();
    void stop();

    void setDropRate(double percent) { dropRate_.store(percent); }
    void setReplyDelayMs(int ms) { replyDelayMs_.store(ms); }
    void setArmed(bool armed) { armed_.store(armed); }
    bool armed() const { return armed_.load(); }

    Stats stats() const;

private:
    void loop();
    void handleFrame(const Frame& request, const uint8_t raw[kFrameSize]);
    std::vector<uint8_t> makeReplyBody(const Frame& request, uint8_t* resultCode);

    // 模拟器里的「固件状态」：参数值、定高开关、配对状态都由这里承载
    void ensureParamInit();
    Telemetry makeTelemetry() const;
    float simSeconds() const;

    Codec& codec_;
    Transport* transport_;
    std::thread worker_;
    std::atomic<bool> running_{false};
    std::atomic<bool> armed_{false};
    std::atomic<double> dropRate_{0.0};
    std::atomic<int> replyDelayMs_{0};
    std::vector<std::string> pendingCliChunks_;
    std::atomic<bool> altHold_{false};
    std::atomic<bool> paired_{false};

    // 配对挑战：pair start 生成、pair confirm 核对（与固件 espnow_link.cpp 行为一致）
    uint8_t pairChallenge_[8] = {0};
    bool pairChallengeValid_ = false;

    mutable std::mutex mutex_;
    std::vector<float> paramValues_;   // 下标 = paramTable() 下标
    bool paramReady_ = false;
    Stats stats_;
    ReplyCache replyCache_;
    std::chrono::steady_clock::time_point startedAt_{};
};

}  // namespace el
