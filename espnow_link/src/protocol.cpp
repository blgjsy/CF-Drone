#include "protocol.h"

#include <cstdio>
#include <cstring>

namespace el {
namespace {

// 默认共享密钥（16 字节）。两端必须一致；正式使用前请用 CLI 的 key 命令或编译期常量替换。
constexpr uint8_t kDefaultKey[16] = {0x43, 0x46, 0x2D, 0x44, 0x72, 0x6F, 0x6E, 0x65,
                                     0x2D, 0x45, 0x4C, 0x2D, 0x32, 0x30, 0x32, 0x36};

inline void putBE16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFF);
}

inline uint16_t getBE16(const uint8_t* p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }

inline void putBE32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)((v >> 24) & 0xFF);
    p[1] = (uint8_t)((v >> 16) & 0xFF);
    p[2] = (uint8_t)((v >> 8) & 0xFF);
    p[3] = (uint8_t)(v & 0xFF);
}

inline uint32_t getBE32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

// 大小写不敏感地比较 14 个十六进制字符
bool hexEquals(const uint8_t* lhs, const char* rhsUpper) {
    for (std::size_t i = 0; i < kLenChecksum; ++i) {
        char a = (char)lhs[i];
        if (a >= 'a' && a <= 'f') a = (char)(a - 'a' + 'A');
        if (a != rhsUpper[i]) return false;
    }
    return true;
}

void hexToText(uint8_t* dst, const Digest& digest) {
    static const char kHex[] = "0123456789ABCDEF";
    for (std::size_t i = 0; i < kDigestBytes; ++i) {
        dst[2 * i] = (uint8_t)kHex[(digest[i] >> 4) & 0x0F];
        dst[2 * i + 1] = (uint8_t)kHex[digest[i] & 0x0F];
    }
}

}  // namespace

const char* reqTypeName(uint8_t code) {
    switch (code) {
        case kReqHeartbeat: return "心跳";
        case kReqPing: return "PING";
        case kReqGetStatus: return "取状态";
        case kReqGetVersion: return "取版本";
        case kReqArm: return "解锁";
        case kReqDisarm: return "上锁";
        case kReqMotorTest: return "电机测试";
        case kReqSetParam: return "写参数";
        case kReqGetParam: return "读参数";
        case kReqSaveParams: return "保存参数";
        case kReqCalibrate: return "校准";
        case kReqAltHold: return "定高";
        case kReqGetTelemetry: return "取遥测";
        case kReqGetLog: return "取日志";
        case kReqPairStart: return "配对请求";
        case kReqPairConfirm: return "配对确认";
        case kReqPairStatus: return "配对状态";
        case kReqCliExec: return "执行 CLI";
        case kReqCliChunk: return "CLI 分片";
        case kReqCliChunkNack: return "补发 CLI 分片";
        default: return "未知类型";
    }
}

const char* resultName(uint8_t code) {
    switch (code) {
        case kResOk: return "OK";
        case kResBadArg: return "参数错误";
        case kResUnsupported: return "不支持";
        case kResBusy: return "忙";
        case kResDenied: return "被拒绝";
        case kResInternal: return "内部错误";
        default: return "未知结果";
    }
}

// ---------------------------------------------------------------- Codec

Codec::Codec() {
    std::memcpy(key_.data(), kDefaultKey, sizeof(kDefaultKey));
}

void Codec::setKey(const uint8_t* key, std::size_t len) {
    key_.fill(0);
    const std::size_t n = (len < key_.size()) ? len : key_.size();
    if (key != nullptr && n > 0) std::memcpy(key_.data(), key, n);
}

bool Codec::setKeyHex(const std::string& hex) {
    std::array<uint8_t, 32> tmp{};
    std::size_t n = 0;
    if (!fromHex(hex, tmp.data(), tmp.size(), &n)) return false;
    if (n == 0) return false;
    setKey(tmp.data(), n);
    return true;
}

void Codec::encode(const Frame& frame, uint8_t out[kFrameSize]) const {
    std::memset(out, 0, kFrameSize);

    // 包类型：'A' / 'B' + 0x00
    out[kOffType] = (uint8_t)frame.type;
    out[kOffType + 1] = 0x00;

    // 设备 ID：4 字节大端（示例 40 08 A1 落在低 3 字节）
    putBE32(out + kOffDeviceId, frame.deviceId);

    // 协议 ID：10 个 ASCII，右补 '0'
    std::memset(out + kOffProtocol, '0', kLenProtocol);
    {
        std::size_t n = 0;
        while (n < kLenProtocol && frame.protocol[n] != '\0') {
            out[kOffProtocol + n] = (uint8_t)frame.protocol[n];
            ++n;
        }
    }

    // 请求 ID：2 字节大端
    putBE16(out + kOffRequestId, frame.requestId);

    // 请求类型及内容
    out[kOffPayload] = frame.typeCode;
    out[kOffPayload + 1] = frame.result;
    std::size_t bodyLen = frame.body.size();
    if (bodyLen > kMaxBody) bodyLen = kMaxBody;
    putBE16(out + kOffPayload + 2, (uint16_t)bodyLen);
    if (bodyLen > 0) std::memcpy(out + kOffPayload + kPayloadHeader, frame.body.data(), bodyLen);
    // 其余保持 0x00（草稿的「不足部分补 00」）

    // 本请求检验：MD5(0..221) 前 7 字节
    hexToText(out + kOffChecksum, md5(out, kChecksumCover));

    // 验证信息：HMAC-MD5(0..235) 前 7 字节
    hexToText(out + kOffSignature, hmacMd5(key_.data(), key_.size(), out, kSignatureCover));
}

bool Codec::verifyChecksum(const uint8_t in[kFrameSize]) const {
    const Digest d = md5(in, kChecksumCover);
    char text[kLenChecksum + 1] = {0};
    static const char kHex[] = "0123456789ABCDEF";
    for (std::size_t i = 0; i < kDigestBytes; ++i) {
        text[2 * i] = kHex[(d[i] >> 4) & 0x0F];
        text[2 * i + 1] = kHex[d[i] & 0x0F];
    }
    return hexEquals(in + kOffChecksum, text);
}

bool Codec::verifySignature(const uint8_t in[kFrameSize]) const {
    const Digest d = hmacMd5(key_.data(), key_.size(), in, kSignatureCover);
    char text[kLenChecksum + 1] = {0};
    static const char kHex[] = "0123456789ABCDEF";
    for (std::size_t i = 0; i < kDigestBytes; ++i) {
        text[2 * i] = kHex[(d[i] >> 4) & 0x0F];
        text[2 * i + 1] = kHex[d[i] & 0x0F];
    }
    return hexEquals(in + kOffSignature, text);
}

bool Codec::verify(const uint8_t in[kFrameSize]) const {
    if (in == nullptr) return false;
    if (in[kOffType] != (uint8_t)PktType::Request && in[kOffType] != (uint8_t)PktType::Reply) {
        return false;
    }
    if (in[kOffType + 1] != 0x00) return false;
    return verifyChecksum(in) && verifySignature(in);
}

bool Codec::decode(const uint8_t in[kFrameSize], Frame* out) const {
    if (out == nullptr || !verify(in)) return false;

    Frame f;
    f.type = (PktType)in[kOffType];
    f.deviceId = getBE32(in + kOffDeviceId);
    std::memset(f.protocol, 0, sizeof(f.protocol));
    std::memcpy(f.protocol, in + kOffProtocol, kLenProtocol);
    f.protocol[kLenProtocol] = '\0';
    f.requestId = getBE16(in + kOffRequestId);
    f.typeCode = in[kOffPayload];
    f.result = in[kOffPayload + 1];
    std::size_t bodyLen = getBE16(in + kOffPayload + 2);
    if (bodyLen > kMaxBody) bodyLen = kMaxBody;  // 越界长度按上限截断
    f.body.assign(in + kOffPayload + kPayloadHeader, in + kOffPayload + kPayloadHeader + bodyLen);
    *out = f;
    return true;
}

std::string Codec::describe(const uint8_t in[kFrameSize]) const {
    char line[256];
    const bool ok = verify(in);
    std::snprintf(line, sizeof(line), "%c dev=%06X proto=%.10s rid=0x%04X type=0x%02X(%s) res=%u len=%u ok=%d",
                  (char)in[kOffType], getBE32(in + kOffDeviceId), (const char*)(in + kOffProtocol),
                  getBE16(in + kOffRequestId), in[kOffPayload], reqTypeName(in[kOffPayload]),
                  (unsigned)in[kOffPayload + 1], (unsigned)getBE16(in + kOffPayload + 2),
                  ok ? 1 : 0);
    return std::string(line);
}

// ---------------------------------------------------------------- RequestIdPool

uint16_t RequestIdPool::alloc() {
    for (uint16_t id = 0; id < kSpace; ++id) {
        bool used = false;
        for (uint16_t r : recent_) {
            if (r == id) {
                used = true;
                break;
            }
        }
        if (!used) {
            for (uint16_t r : inFlight_) {
                if (r == id) {
                    used = true;
                    break;
                }
            }
        }
        if (!used) {
            inFlight_.push_back(id);
            return id;
        }
    }
    // 理论上不会到这里（16 个 ID、历史 10 条），兜底：踢掉最老的
    if (!recent_.empty()) recent_.pop_front();
    const uint16_t id = (uint16_t)(inFlight_.size() % kSpace);
    inFlight_.push_back(id);
    return id;
}

void RequestIdPool::release(uint16_t id) {
    for (std::size_t i = 0; i < inFlight_.size(); ++i) {
        if (inFlight_[i] == id) {
            inFlight_.erase(inFlight_.begin() + (std::ptrdiff_t)i);
            break;
        }
    }
    recent_.push_back(id);
    while (recent_.size() > kHistory) recent_.pop_front();
}

bool RequestIdPool::isRecent(uint16_t id) const {
    for (uint16_t r : recent_) {
        if (r == id) return true;
    }
    return false;
}

std::string RequestIdPool::describe() const {
    std::string s = "最近用过的 ID：";
    if (recent_.empty()) {
        s += "(无)";
    } else {
        char tmp[8];
        for (uint16_t r : recent_) {
            std::snprintf(tmp, sizeof(tmp), "%X ", (unsigned)r);
            s += tmp;
        }
    }
    s += "  在途：";
    if (inFlight_.empty()) {
        s += "(无)";
    } else {
        char tmp[8];
        for (uint16_t r : inFlight_) {
            std::snprintf(tmp, sizeof(tmp), "%X ", (unsigned)r);
            s += tmp;
        }
    }
    return s;
}

// ---------------------------------------------------------------- ReplyCache

void ReplyCache::put(uint16_t requestId, const uint8_t frame[kFrameSize]) {
    // 同 ID 已存在：覆盖并提到最新
    for (auto it = entries_.begin(); it != entries_.end(); ++it) {
        if (it->requestId == requestId) {
            std::memcpy(it->data.data(), frame, kFrameSize);
            return;
        }
    }
    Entry e;
    e.requestId = requestId;
    std::memcpy(e.data.data(), frame, kFrameSize);
    entries_.push_back(e);
    while (entries_.size() > kMax) entries_.pop_front();
}

bool ReplyCache::get(uint16_t requestId, uint8_t out[kFrameSize]) const {
    for (const Entry& e : entries_) {
        if (e.requestId == requestId) {
            std::memcpy(out, e.data.data(), kFrameSize);
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------- FrameParser

void FrameParser::feed(const uint8_t* data, std::size_t len) {
    if (data == nullptr || len == 0) return;
    buf_.insert(buf_.end(), data, data + len);
    // 防止长期收垃圾把内存吃光：只保留最后 4 帧的余量
    constexpr std::size_t kKeep = kFrameSize * 4;
    while (buf_.size() > kKeep) {
        buf_.pop_front();
        ++dropped_;
    }
}

bool FrameParser::next(const Codec& codec, uint8_t out[kFrameSize]) {
    if (buf_.size() < kFrameSize) return false;

    uint8_t tmp[kFrameSize];
    const std::size_t last = buf_.size() - kFrameSize;
    for (std::size_t off = 0; off <= last; ++off) {
        const uint8_t t0 = buf_[off];
        if (t0 != (uint8_t)PktType::Request && t0 != (uint8_t)PktType::Reply) continue;
        if (buf_[off + 1] != 0x00) continue;
        for (std::size_t i = 0; i < kFrameSize; ++i) tmp[i] = buf_[off + i];
        if (!codec.verify(tmp)) continue;
        std::memcpy(out, tmp, kFrameSize);
        const std::size_t consume = off + kFrameSize;
        for (std::size_t i = 0; i < consume; ++i) buf_.pop_front();
        return true;
    }

    // 没有可用的帧头：保留末尾 kFrameSize-1 字节，其余丢弃
    constexpr std::size_t kKeepTail = kFrameSize - 1;
    while (buf_.size() > kKeepTail) {
        buf_.pop_front();
        ++dropped_;
    }
    return false;
}

void FrameParser::reset() {
    buf_.clear();
    dropped_ = 0;
}

}  // namespace el
