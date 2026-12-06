#include "station.h"

#include <algorithm>

#include <cstdio>
#include <cstring>

#include "drone_sim.h"

namespace el {
namespace {

constexpr const char* kDefaultKey = "CF-Drone-EL-2026";

std::vector<uint8_t> pack16BE(uint16_t v) {
    return {(uint8_t)(v >> 8), (uint8_t)(v & 0xFF)};
}

void appendF32LE(std::vector<uint8_t>* out, float value) {
    uint32_t raw = 0;
    std::memcpy(&raw, &value, sizeof(raw));
    out->push_back((uint8_t)(raw & 0xFF));
    out->push_back((uint8_t)((raw >> 8) & 0xFF));
    out->push_back((uint8_t)((raw >> 16) & 0xFF));
    out->push_back((uint8_t)((raw >> 24) & 0xFF));
}

float readF32LE(const std::vector<uint8_t>& buf, std::size_t off) {
    const uint32_t raw = (uint32_t)buf[off] | ((uint32_t)buf[off + 1] << 8) |
                         ((uint32_t)buf[off + 2] << 16) | ((uint32_t)buf[off + 3] << 24);
    float value = 0.0f;
    std::memcpy(&value, &raw, sizeof(value));
    return value;
}

}  // namespace

Station::Station() {
    LoopbackTransport::pair(&pcLoop_, &droneLoop_);
    codec_.setKey(reinterpret_cast<const uint8_t*>(kDefaultKey), std::strlen(kDefaultKey));
    simCodec_.setKey(reinterpret_cast<const uint8_t*>(kDefaultKey), std::strlen(kDefaultKey));
    std::string err;
    if (!rebuildLink(&pcLoop_, &err)) {
        std::fprintf(stderr, "初始化链路失败：%s\n", err.c_str());
    }
}

Station::~Station() {
    if (sim_) sim_->stop();
    if (link_) link_->stop();
    serial_.close();
}

bool Station::rebuildLink(Transport* transport, std::string* err) {
    if (link_) link_->stop();
    link_ = std::make_unique<Link>(codec_, transport);
    link_->start();
    Link::FrameHandler keep = userFrameHandler_;
    setFrameHandler(std::move(keep));  // 新链路也要挂上分片收集器
    if (err) err->clear();
    return true;
}

bool Station::startSim(std::string* err) {
    useSim_ = true;
    serial_.close();
    if (sim_) sim_->stop();
    sim_ = std::make_unique<DroneSim>(simCodec_, &droneLoop_);
    sim_->start();
    const bool ok = rebuildLink(&pcLoop_, err);
    connected_ = ok;
    if (ok && err) *err = std::string();
    return ok;
}

bool Station::openSerial(const std::string& port, int baud, std::string* err) {
    if (sim_) sim_->stop();
    sim_.reset();
    useSim_ = false;
    baud_ = baud;
    std::string openError;
    if (!serial_.open(port, baud, &openError)) {
        if (err) *err = openError.empty() ? "串口打不开" : openError;
        serial_.close();
        useSim_ = true;
        connected_ = false;
        rebuildLink(&pcLoop_, nullptr);
        return false;
    }
    const bool ok = rebuildLink(&serial_, err);
    if (!ok && err && err->empty()) *err = "链路启动失败";
    connected_ = ok;
    return ok;
}

void Station::closeLink() {
    if (sim_) sim_->stop();
    sim_.reset();
    serial_.close();
    useSim_ = true;
    connected_ = false;
    rebuildLink(&pcLoop_, nullptr);
}

// ---------------------------------------------------------------- 主控直连
bool Station::openDroneSerial(const std::string& port, int baud, std::string* err) {
    std::lock_guard<std::mutex> lock(droneMutex_);
    droneSerial_.close();
    if (!droneSerial_.open(port, baud, err)) return false;
    // 丢掉上电横幅/残留字节，免得第一条命令读回来一堆无关文本
    uint8_t scratch[256];
    for (int i = 0; i < 8; ++i) {
        if (droneSerial_.read(scratch, sizeof(scratch), 20) <= 0) break;
    }
    return true;
}

void Station::closeDroneSerial() {
    std::lock_guard<std::mutex> lock(droneMutex_);
    droneSerial_.close();
}

std::string Station::droneSerialName() const {
    return droneSerial_.isOpen() ? droneSerial_.name() : std::string();
}

bool Station::cliLocal(const std::string& command, std::string* out, std::string* err) {
    std::lock_guard<std::mutex> lock(droneMutex_);
    if (!droneSerial_.isOpen()) {
        if (err != nullptr) *err = "主控串口没打开";
        return false;
    }
    std::string line = command;
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
    line += "\r\n";
    if (!droneSerial_.write(reinterpret_cast<const uint8_t*>(line.data()), line.size())) {
        if (err != nullptr) *err = "写主控串口失败";
        return false;
    }

    // 读到「静默 120ms 且出现过 >0 字节」为止，最长 2 秒。
    std::string text;
    uint8_t buf[256];
    int idleMs = 0;
    const int kTotalLimitMs = 2000;
    for (int waited = 0; waited < kTotalLimitMs; waited += 20) {
        const int n = droneSerial_.read(buf, sizeof(buf), 20);
        if (n > 0) {
            text.append(reinterpret_cast<const char*>(buf), (std::size_t)n);
            idleMs = 0;
            if (text.size() > 8192) break;
        } else {
            idleMs += 20;
            if (!text.empty() && idleMs >= 120) break;
        }
    }

    // 去掉命令回显与行首提示符
    std::size_t start = 0;
    const std::string echo = command + "\r\n";
    if (text.compare(0, echo.size(), echo) == 0) start = echo.size();
    while (start < text.size() && (text[start] == '>' || text[start] == ' ')) ++start;
    *out = text.substr(start);
    if (out->empty()) {
        if (err != nullptr) *err = "主控串口没有输出（检查波特率/是否被网页或其他程序占用）";
        return false;
    }
    return true;
}

std::string Station::linkName() const {
    if (!connected_) return "未连接";
    if (useSim_) return "内置模拟";
    return serial_.name();
}

Link::Stats Station::stats() const {
    return link_ ? link_->stats() : Link::Stats();
}

void Station::setFrameHandler(Link::FrameHandler handler) {
    userFrameHandler_ = std::move(handler);
    if (!link_) return;
    // 我们自己也要看帧：远程 CLI 的长输出是分片推过来的
    link_->setFrameHandler([this](const Frame& frame) {
        if (frame.typeCode == kReqCliChunk && frame.body.size() >= 2) {
            const std::size_t seq = frame.body[0];
            const std::size_t len = frame.body[1];
            std::lock_guard<std::mutex> lock(chunkMutex_);
            if (frame.body.size() >= 2 + len)
                chunkStore_[static_cast<std::uint16_t>(seq)] =
                    std::string(reinterpret_cast<const char*>(frame.body.data() + 2), len);
        }
        if (userFrameHandler_) userFrameHandler_(frame);
    });
}

Link::Reply Station::request(uint8_t typeCode, const std::vector<uint8_t>& body) {
    if (!link_) {
        Link::Reply reply;
        reply.error = "链路未初始化";
        return reply;
    }
    return link_->request(typeCode, body, attempts_, timeoutMs_);
}

bool Station::cliExec(const std::string& command, std::string* out, std::string* err) {
    if (out) out->clear();
    if (command.empty()) {
        if (err) *err = "命令为空";
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(chunkMutex_);
        chunkExpected_ = 0;
        chunkStore_.clear();
    }

    const std::vector<uint8_t> body(command.begin(), command.end());
    const Link::Reply reply = request(kReqCliExec, body);
    if (!reply.ok) {
        if (err) *err = reply.error.empty() ? "无人机没有回执" : reply.error;
        return false;
    }
    if (reply.body.empty()) {
        if (err) *err = "回执为空";
        return false;
    }

    const uint8_t marker = reply.body[0];
    if (marker == kCliText) {
        if (out) out->assign(reply.body.begin() + 1, reply.body.end());
        return true;
    }
    if (marker != kCliChunked || reply.body.size() < 3) {
        if (err) *err = "不认识的回执格式";
        return false;
    }

    const std::size_t frames = ((std::size_t)reply.body[1] << 8) | reply.body[2];
    {
        std::lock_guard<std::mutex> lock(chunkMutex_);
        chunkExpected_ = static_cast<std::uint16_t>(frames);
        // 注意：不清 chunkStore_ —— 分片可能已经先于回执到达
    }

    // 等分片收齐；缺片就发 0x42 让无人机只补没收到的那几片（每片本身都带校验与签名）
    int rounds = 0;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    std::vector<std::uint16_t> missing;
    for (;;) {
        missing.clear();
        {
            std::lock_guard<std::mutex> lock(chunkMutex_);
            for (std::size_t i = 0; i < frames; ++i) {
                const auto seq = static_cast<std::uint16_t>(i);
                if (chunkStore_.find(seq) == chunkStore_.end()) missing.push_back(seq);
            }
            if (missing.empty()) break;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            if (rounds >= 3 || missing.size() > 16) {
                if (err)
                    *err = "命令输出缺片：还有 " + std::to_string(missing.size()) + " 片没到（已请求补发 " +
                           std::to_string(rounds) + " 次）";
                return false;
            }
            std::vector<uint8_t> nack;
            nack.push_back(static_cast<uint8_t>(missing.size()));
            for (auto seq : missing) nack.push_back(static_cast<uint8_t>(seq));
            (void)request(kReqCliChunkNack, nack);  // 补发请求失败就等下一轮超时
            ++rounds;
            deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
            continue;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    std::lock_guard<std::mutex> lock(chunkMutex_);
    for (std::size_t i = 0; i < frames; ++i) {
        const auto it = chunkStore_.find(static_cast<std::uint16_t>(i));
        if (it != chunkStore_.end() && out) out->append(it->second);
    }
    return true;
}

bool Station::fetchTelemetry(Telemetry* out, std::string* err) {
    const Link::Reply reply = request(kReqGetTelemetry);
    if (!reply.ok) {
        if (err) *err = reply.error.empty() ? "无人机没有回执" : reply.error;
        return false;
    }
    if (!decodeTelemetry(reply.body.data(), reply.body.size(), out)) {
        if (err) *err = "遥测内容长度不对";
        return false;
    }
    return true;
}

bool Station::fetchParams(std::vector<std::pair<uint16_t, float>>* out, std::string* err) {
    out->clear();
    uint16_t start = 0;
    for (int guard = 0; guard < 64; ++guard) {
        // 4 字节 = 分页请求 [起始索引][本页最多条数]
        std::vector<uint8_t> body = pack16BE(start);
        const std::vector<uint8_t> countBytes = pack16BE((uint16_t)kMaxParamsPerFrame);
        body.insert(body.end(), countBytes.begin(), countBytes.end());
        const Link::Reply reply = request(kReqGetParam, body);
        if (!reply.ok) {
            if (err) *err = reply.error.empty() ? "无人机没有回执" : reply.error;
            return false;
        }
        if (reply.body.size() < 4) {
            if (err) *err = "参数回执格式不对";
            return false;
        }
        const uint16_t pageStart = (uint16_t)(((uint16_t)reply.body[0] << 8) | reply.body[1]);
        const uint16_t count = (uint16_t)(((uint16_t)reply.body[2] << 8) | reply.body[3]);
        std::size_t off = 4;
        for (uint16_t i = 0; i < count; ++i) {
            if (off + 6 > reply.body.size()) {
                if (err) *err = "参数回执被截断";
                return false;
            }
            const uint16_t id = (uint16_t)(((uint16_t)reply.body[off] << 8) | reply.body[off + 1]);
            out->push_back({id, readF32LE(reply.body, off + 2)});
            off += 6;
        }
        if (count == 0) return true;  // 没有了
        start = (uint16_t)(pageStart + count);
        if (out->size() > 512) return true;
    }
    return true;
}

bool Station::writeParam(uint16_t id, float value, std::string* err) {
    std::vector<uint8_t> body = pack16BE(id);
    appendF32LE(&body, value);
    const Link::Reply reply = request(kReqSetParam, body);
    if (!reply.ok) {
        if (err) *err = reply.error.empty() ? "无人机没有回执" : reply.error;
        return false;
    }
    if (reply.body.size() >= 2) {
        const uint16_t applied = (uint16_t)(((uint16_t)reply.body[0] << 8) | reply.body[1]);
        if (applied == 0) {
            if (err) *err = "无人机拒绝了这个值（超出允许范围）";
            return false;
        }
    }
    return true;
}

bool Station::saveParams(std::string* err) {
    const Link::Reply reply = request(kReqSaveParams);
    if (!reply.ok) {
        if (err) *err = reply.error.empty() ? "无人机没有回执" : reply.error;
        return false;
    }
    return true;
}

void Station::setAttempts(int attempts) {
    attempts_ = attempts < 1 ? 1 : (attempts > 3 ? 3 : attempts);
}

void Station::setTimeoutMs(int ms) { timeoutMs_ = ms < 20 ? 20 : ms; }

void Station::setCodecIdentity(uint32_t deviceId, const std::string& protocolId) {
    DeviceIdentity id = codec_.identity();
    id.deviceId = deviceId;
    std::snprintf(id.protocol, sizeof(id.protocol), "%s", protocolId.c_str());
    codec_.setIdentity(id);
    simCodec_.setIdentity(id);
}

std::string Station::listPorts() { return SerialTransport::listPorts(); }


bool Station::dronePortPresent() const {
    if (!droneSerial_.isOpen()) return false;
    const std::string list = SerialTransport::listPorts();
    const std::string want = droneSerial_.name();
    if (want.empty()) return false;
    return list.find(want) != std::string::npos;
}

}  // namespace el

