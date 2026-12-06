#include "drone_sim.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace el {
namespace {

std::string formatStatus(bool armed, int64_t uptimeMs) {
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "armed=%d uptime=%lldms batt=3.90V alt=0.00m tof=-- flow=-- mode=stab",
                  armed ? 1 : 0, (long long)uptimeMs);
    return std::string(buf);
}

uint16_t readBE16(const std::vector<uint8_t>& data, std::size_t offset) {
    if (offset + 1 >= data.size()) return 0;
    return (uint16_t)(((uint16_t)data[offset] << 8) | data[offset + 1]);
}


void pushF32LE(std::vector<uint8_t>* out, float v) {
    uint8_t raw[4];
    std::memcpy(raw, &v, 4);
    out->insert(out->end(), raw, raw + 4);
}

float readF32LE(const std::vector<uint8_t>& data, std::size_t offset) {
    float v = 0.0f;
    if (offset + 4 > data.size()) return v;
    std::memcpy(&v, data.data() + offset, 4);
    return v;
}

void pushBE16(std::vector<uint8_t>* out, uint16_t v) {
    out->push_back((uint8_t)((v >> 8) & 0xFF));
    out->push_back((uint8_t)(v & 0xFF));
}

}  // namespace

DroneSim::DroneSim(Codec& codec, Transport* transport) : codec_(codec), transport_(transport) {
    startedAt_ = std::chrono::steady_clock::now();
}

DroneSim::~DroneSim() { stop(); }

void DroneSim::start() {
    if (running_.exchange(true)) return;
    startedAt_ = std::chrono::steady_clock::now();
    worker_ = std::thread(&DroneSim::loop, this);
}

void DroneSim::stop() {
    if (!running_.exchange(false)) return;
    if (worker_.joinable()) worker_.join();
}

DroneSim::Stats DroneSim::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void DroneSim::loop() {
    uint8_t buffer[512];
    FrameParser parser;
    uint8_t raw[kFrameSize];

    while (running_.load()) {
        if (transport_ == nullptr || !transport_->isOpen()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            continue;
        }
        const int n = transport_->read(buffer, sizeof(buffer), 30);
        if (n > 0) {
            parser.feed(buffer, (std::size_t)n);
        } else if (n < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            continue;
        }

        while (parser.next(codec_, raw)) {
            Frame frame;
            if (!codec_.decode(raw, &frame)) {
                std::lock_guard<std::mutex> lock(mutex_);
                ++stats_.badFrames;
                continue;
            }
            if (frame.type != PktType::Request) continue;  // 只处理请求
            handleFrame(frame, raw);
        }
    }
}

void DroneSim::handleFrame(const Frame& request, const uint8_t raw[kFrameSize]) {
    (void)raw;
    uint8_t cached[kFrameSize];

    // 重复请求（同 ID）：不重复执行，直接把上次的回执原样再发一遍
    if (replyCache_.get(request.requestId, cached)) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.duplicates;
        }
        const int delay = replyDelayMs_.load();
        if (delay > 0) std::this_thread::sleep_for(std::chrono::milliseconds(delay));
        if (transport_ != nullptr && transport_->isOpen()) transport_->write(cached, kFrameSize);
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++stats_.requests;
    }

    uint8_t resultCode = kResOk;
    const std::vector<uint8_t> body = makeReplyBody(request, &resultCode);

    // 模拟丢包：不回复，让发送端触发重发
    double drop = dropRate_.load();
    if (drop > 0.0) {
        const double dice = (double)(std::rand() % 10000) / 100.0;
        if (dice < drop) {
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.dropped;
            return;
        }
    }

    const int delay = replyDelayMs_.load();
    if (delay > 0) std::this_thread::sleep_for(std::chrono::milliseconds(delay));

    Frame reply;
    reply.type = PktType::Reply;
    reply.deviceId = request.deviceId;
    std::memcpy(reply.protocol, request.protocol, sizeof(reply.protocol));
    reply.protocol[kLenProtocol] = '\0';
    reply.requestId = request.requestId;
    reply.typeCode = request.typeCode;
    reply.result = resultCode;
    reply.body = body;

    uint8_t wire[kFrameSize];
    codec_.encode(reply, wire);
    replyCache_.put(request.requestId, wire);  // 供后续重复请求复用

    if (transport_ != nullptr && transport_->isOpen()) {
        if (transport_->write(wire, kFrameSize)) {
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.replies;
        }
    }

    // 长输出被切成多帧：回执发完以后，像真固件那样把 0x41 分片逐帧推过去
    if (!pendingCliChunks_.empty()) {
        const std::size_t parts = pendingCliChunks_.size();
        for (std::size_t i = 0; i < parts; ++i) {
            const std::string& part = pendingCliChunks_[i];
            Frame chunk;
            chunk.type = PktType::Reply;
            chunk.deviceId = request.deviceId;
            std::memcpy(chunk.protocol, request.protocol, sizeof(chunk.protocol));
            chunk.protocol[kLenProtocol] = '\0';
            chunk.requestId = request.requestId;
            chunk.typeCode = kReqCliChunk;
            chunk.result = kResOk;
            chunk.body.push_back((uint8_t)i);
            chunk.body.push_back((uint8_t)part.size());
            chunk.body.insert(chunk.body.end(), part.begin(), part.end());
            uint8_t chunkWire[kFrameSize];
            codec_.encode(chunk, chunkWire);
            if (transport_ != nullptr && transport_->isOpen()) transport_->write(chunkWire, kFrameSize);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        pendingCliChunks_.clear();
    }
}

void DroneSim::ensureParamInit() {
    if (paramReady_) return;
    paramValues_.resize(paramCount());
    for (std::size_t i = 0; i < paramCount(); ++i) paramValues_[i] = paramTable()[i].defaultValue;
    paramReady_ = true;
}

float DroneSim::simSeconds() const {
    return (float)std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now() - startedAt_)
               .count() /
           1000.0f;
}

// 合成一份「看起来在飞」的遥测：姿态缓慢摆动、角速度是姿态的导数、油门随解锁变化
Telemetry DroneSim::makeTelemetry() const {
    const float t = simSeconds();
    Telemetry tele;
    const bool armed = armed_.load();
    tele.flags = kTeleImuOk | kTeleBaroOk | kTeleMagOk | kTeleTofOk | kTeleFlowOk;
    if (armed) tele.flags |= kTeleArmed;
    if (altHold_.load()) tele.flags |= kTeleAltHold;
    tele.mode = altHold_.load() ? kModeAltHold : kModeStabilize;
    tele.failsafe = 0;
    tele.rcSource = kRcWeb;
    tele.filter = 2;
    tele.uptimeS = (uint32_t)t;
    tele.loopUs = 2000;

    tele.roll = 6.0f * std::sin(t * 1.7f);
    tele.pitch = 4.0f * std::sin(t * 2.3f + 1.0f);
    tele.yaw = 30.0f * std::sin(t * 0.2f);
    tele.gx = 6.0f * 1.7f * std::cos(t * 1.7f);
    tele.gy = 4.0f * 2.3f * std::cos(t * 2.3f + 1.0f);
    tele.gz = 30.0f * 0.2f * std::cos(t * 0.2f);

    tele.batV = 3.95f - 0.10f * (armed ? 1.0f : 0.0f) - 0.002f * (t > 60.0f ? 60.0f : t);
    tele.altM = 1.2f + 0.15f * std::sin(t * 0.9f);
    tele.baroAltM = tele.altM + 0.05f * std::sin(t * 3.1f);
    tele.tofM = 1.20f + 0.02f * std::sin(t * 5.0f);
    tele.magHeading = std::fmod(tele.yaw + 180.0f, 360.0f);
    tele.flowVx = 0.05f * std::sin(t * 1.1f);
    tele.flowVy = 0.04f * std::cos(t * 0.9f);

    tele.throttle = armed ? (uint16_t)(350 + 20 * std::sin(t * 0.5f)) : 0;
    const int base = armed ? 340 : 0;
    for (int i = 0; i < 4; ++i) {
        const float wobble = 12.0f * std::sin(t * 2.0f + (float)i);
        tele.motor[i] = (uint16_t)std::max(0.0f, (float)base + wobble);
    }
    tele.heapFreeKb = 92;
    tele.imuAgeMs = 3;
    tele.failsafeCount = 0;

    // v2 传感器原始量：气压按标准大气粗算，磁力计给「指向北方偏一点」的假数据
    tele.baroPa = 101325.0f - 12.0f * tele.baroAltM;
    tele.baroTempC = 26.5f + 0.3f * std::sin(t * 0.1f);
    const float hdg = tele.magHeading * 3.14159265f / 180.0f;
    tele.magX = (int16_t)(220.0f * std::cos(hdg));
    tele.magY = (int16_t)(220.0f * std::sin(hdg));
    tele.magZ = (int16_t)(-90.0f + 3.0f * std::sin(t * 0.7f));
    tele.flowQuality = (uint8_t)(180 + (int)(30.0f * std::sin(t * 2.0f)));
    return tele;
}

std::vector<uint8_t> DroneSim::makeReplyBody(const Frame& request, uint8_t* resultCode) {
    const int64_t uptimeMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - startedAt_)
                                 .count();
    std::string text;
    std::vector<uint8_t> binary;

    switch (request.typeCode) {
        case kReqHeartbeat:
            *resultCode = kResOk;
            text = "hb";
            break;
        case kReqPing: {
            *resultCode = kResOk;
            // 回带 4 字节运行时长，便于核对往返延迟
            const uint32_t up = (uint32_t)uptimeMs;
            binary.push_back((uint8_t)((up >> 24) & 0xFF));
            binary.push_back((uint8_t)((up >> 16) & 0xFF));
            binary.push_back((uint8_t)((up >> 8) & 0xFF));
            binary.push_back((uint8_t)(up & 0xFF));
            return binary;
        }
        case kReqGetStatus:
            *resultCode = kResOk;
            text = formatStatus(armed_.load(), uptimeMs);
            break;
        case kReqGetVersion:
            *resultCode = kResOk;
            text = "v1.0.0-sim(250B)";
            break;
        case kReqArm:
            *resultCode = kResOk;
            armed_.store(true);
            text = "ARMED";
            break;
        case kReqDisarm:
            *resultCode = kResOk;
            armed_.store(false);
            text = "DISARMED";
            break;
        case kReqMotorTest: {
            *resultCode = kResOk;
            const uint8_t motor = request.body.empty() ? 0 : request.body[0];
            const uint16_t throttle = readBE16(request.body, 1);
            const uint16_t ms = readBE16(request.body, 3);
            char buf[80];
            std::snprintf(buf, sizeof(buf), "motor=%u thr=%u/1000 ms=%u", (unsigned)motor,
                          (unsigned)throttle, (unsigned)ms);
            text = buf;
            break;
        }
        case kReqCalibrate:
            *resultCode = kResOk;
            text = "gyro calibrated (sim)";
            break;
        case kReqAltHold:
            *resultCode = kResOk;
            if (!armed_.load()) {
                *resultCode = kResDenied;
                text = "denied: not armed";
            } else {
                altHold_.store(!altHold_.load());
                text = altHold_.load() ? "althold on" : "althold off";
            }
            break;
        case kReqGetTelemetry:
            *resultCode = kResOk;
            return encodeTelemetry(makeTelemetry());
        case kReqGetParam: {
            ensureParamInit();
            uint16_t begin = 0;
            uint16_t count = 0;
            if (request.body.size() >= 4) {
                // 分页： [起始索引][本页最多条数]
                begin = readBE16(request.body, 0);
                const uint16_t want = readBE16(request.body, 2);
                // 越界就回空页（count=0），上层据此结束翻页；不能回卷成 0，否则会无限翻
                if (begin < paramCount()) {
                    std::size_t limit = want == 0 ? kMaxParamsPerFrame : (std::size_t)want;
                    limit = std::min<std::size_t>(limit, kMaxParamsPerFrame);
                    count = (uint16_t)std::min<std::size_t>(limit, paramCount() - begin);
                }
            } else if (request.body.size() >= 2) {
                // 单读：内容就是参数 ID（2 字节），回一页一条
                const uint16_t id = readBE16(request.body, 0);
                for (std::size_t i = 0; i < paramCount(); ++i) {
                    if (paramTable()[i].id != id) continue;
                    begin = (uint16_t)i;
                    count = 1;
                    break;
                }
            } else {
                begin = 0;
                count = (uint16_t)std::min<std::size_t>(kMaxParamsPerFrame, paramCount());
            }
            pushBE16(&binary, begin);
            pushBE16(&binary, count);
            for (uint16_t i = 0; i < count; ++i) {
                const ParamInfo& info = paramTable()[begin + i];
                pushBE16(&binary, info.id);
                pushF32LE(&binary, paramValues_[begin + i]);
            }
            *resultCode = kResOk;
            return binary;
        }
        case kReqSetParam: {
            ensureParamInit();
            uint16_t applied = 0;
            uint16_t rejected = 0;
            std::size_t off = 0;
            while (off + 6 <= request.body.size()) {
                const uint16_t id = readBE16(request.body, off);
                off += 2;
                const float value = readF32LE(request.body, off);
                off += 4;
                const ParamInfo* info = findParamById(id);
                if (info == nullptr || !paramValueInRange(*info, value)) {
                    ++rejected;
                    continue;
                }
                paramValues_[(std::size_t)(info - paramTable())] = value;
                ++applied;
            }
            pushBE16(&binary, applied);
            pushBE16(&binary, rejected);
            *resultCode = rejected == 0 ? kResOk : kResBadArg;
            return binary;
        }
        case kReqCliExec: {
            // 模拟器里的「远程 CLI」：生成一段和固件同形的输出，短命令原样回、长命令走分片。
            std::string cmd;
            for (uint8_t b : request.body) cmd.push_back((char)b);
            while (!cmd.empty() && (cmd.back() == ' ' || cmd.back() == '\r' || cmd.back() == '\n')) cmd.pop_back();
            ensureParamInit();
            std::string text;
            if (cmd == "st" || cmd == "status") {
                // 故意凑成 ~1 KB，用来压测「长输出走 0x41 分片」这条路；
                // 形制与固件 cliStatus 一致（四行正文 + 若干行附注）。
                text = "解锁状态：已上锁（开关低位）\r\n";
                text += "姿态：横滚 0.00° 俯仰 0.00° 偏航 0.00°\r\n";
                text += "角速度：X 0.0 Y 0.0 Z 0.0 °/s\r\n";
                text += "IMU 数据：2 ms 前更新 ✓\r\n";
                for (int i = 0; i < 4; ++i)
                    text += "电机 " + std::to_string(i) + "：0 / 0 / 0 / 0\r\n";
                text += "高度：气压 0.00 m  激光 0.00 m  定高 关\r\n";
                text += "电池：3.90 V  堆内存 120 KB  周期 2000 us\r\n";
                for (int i = 0; i < 12; ++i)
                    text += "附注行 " + std::to_string(i) + "：这一段只是为了让输出超过 199 字节，\r\n";
                text += "（模拟器输出结束）\r\n";
            } else if (cmd.empty()) {
                text = "";
            } else {
                text = "模拟器：执行 " + cmd + "\r\n";
            }
            *resultCode = kResOk;
            if (text.size() <= kMaxBody - 1) {
                binary.push_back(kCliText);
                binary.insert(binary.end(), text.begin(), text.end());
            } else {
                binary.push_back(kCliChunked);
                const std::size_t chunkData = kMaxBody - 2;
                const std::size_t parts = (text.size() + chunkData - 1) / chunkData;
                pushBE16(&binary, (uint16_t)parts);
                pendingCliChunks_.clear();
                for (std::size_t i = 0; i < parts; ++i) {
                    std::string part = text.substr(i * chunkData, chunkData);
                    pendingCliChunks_.push_back(part);
                }
            }
            return binary;
        }
        case kReqSaveParams:
            // 真正的固件会在这里写 NVS；模拟器只回「保存成功 + 条目数」
            ensureParamInit();
            *resultCode = kResOk;
            pushBE16(&binary, (uint16_t)paramCount());
            return binary;
        case kReqPairStatus:
            *resultCode = kResOk;
            binary.push_back(paired_.load() ? 1 : 0);
            binary.push_back(1);  // 已具备配对所需密钥
            return binary;
        case kReqPairStart:
            // 与固件一致：生成 8 字节挑战并记下来，pair confirm 时必须原样带回来
            *resultCode = kResOk;
            pairChallenge_[0] = 0x5A;
            for (int i = 1; i < 8; ++i) pairChallenge_[i] = (uint8_t)(i * 17 + 3);
            pairChallengeValid_ = true;
            binary.assign(pairChallenge_, pairChallenge_ + 8);
            return binary;
        case kReqPairConfirm: {
            // 挑战应答：8 字节挑战 + HMAC-MD5(密钥, 挑战) 前 8 字节
            if (request.body.size() < 16 || !pairChallengeValid_) {
                *resultCode = kResBadArg;
                return binary;
            }
            if (std::memcmp(request.body.data(), pairChallenge_, 8) != 0) {
                *resultCode = kResDenied;
                return binary;
            }
            const Digest expected = codec_.hmac(pairChallenge_, 8);
            if (std::memcmp(expected.data(), request.body.data() + 8, 8) != 0) {
                *resultCode = kResDenied;
                return binary;
            }
            pairChallengeValid_ = false;
            paired_.store(true);
            *resultCode = kResOk;
            binary.push_back(1);
            return binary;
        }
        default:
            *resultCode = kResUnsupported;
            text = "unsupported in sim";
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ++stats_.unsupported;
            }
            break;
    }

    return std::vector<uint8_t>(text.begin(), text.end());
}

}  // namespace el
