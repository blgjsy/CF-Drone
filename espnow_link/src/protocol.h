// ESP-NOW 链路 · 数据包编解码（严格 250 字节定长）
//
// 字段顺序按需求文档「固定排序」：
//   包类型 → 设备ID → 请求ID → 请求类型及内容 → 本请求检验 → 验证信息
// 协议 ID 在草稿表格里是独立字段，但固定排序里没有列出，这里放在设备 ID 之后
// （见 docs/protocol.md 的「待确认项①」），偏移一目了然、改起来只是一个常量。
//
// 偏移表（250 字节，多字节整数一律大端）：
//   0   .. 1    包类型      2 字节  'A'=请求（地面→机） 'B'=回执（机→地面），第 2 字节 0x00
//   2   .. 5    设备 ID     4 字节  大端 uint32，低 3 字节为实际 ID（草稿示例 40 08 A1 → 0x004008A1）
//   6   .. 15   协议 ID    10 字节  ASCII，不足右补 '0'（如 "0000000001"）
//   16  .. 17   请求 ID     2 字节  大端 uint16（草稿约定 0x0000-0x000F，本地记最近 10 条）
//   18  .. 221  请求类型及内容 204 字节
//                 [18] 请求类型码  [19] 结果码  [20..21] 内容长度（大端 uint16）
//                 [22..221] 内容（不足补 0x00）
//   222 .. 235  本请求检验  14 字节  MD5(偏移 0..221) 的前 7 字节，大写十六进制
//   236 .. 249  验证信息    14 字节  HMAC-MD5(密钥, 偏移 0..235) 的前 7 字节，大写十六进制
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "md5.h"

namespace el {

// ---------------------------------------------------------------- 常量

constexpr std::size_t kFrameSize = 250;

constexpr std::size_t kOffType = 0;
constexpr std::size_t kOffDeviceId = 2;
constexpr std::size_t kOffProtocol = 6;
constexpr std::size_t kOffRequestId = 16;
constexpr std::size_t kOffPayload = 18;
constexpr std::size_t kOffChecksum = 222;
constexpr std::size_t kOffSignature = 236;

constexpr std::size_t kLenType = 2;
constexpr std::size_t kLenDeviceId = 4;
constexpr std::size_t kLenProtocol = 10;
constexpr std::size_t kLenRequestId = 2;
constexpr std::size_t kLenPayload = 204;
constexpr std::size_t kLenChecksum = 14;
constexpr std::size_t kLenSignature = 14;

// 「本请求检验」覆盖 0..221（不含自己和签名）；「验证信息」覆盖 0..235（含检验）
constexpr std::size_t kChecksumCover = kOffChecksum;
constexpr std::size_t kSignatureCover = kOffSignature;

// 14 个十六进制字符 = 7 字节摘要
constexpr std::size_t kDigestBytes = 7;

// payload 内部布局
constexpr std::size_t kPayloadHeader = 4;  // 类型(1) + 结果(1) + 内容长度(2)
constexpr std::size_t kMaxBody = kLenPayload - kPayloadHeader;  // 200

// 设备默认：草稿示例 40 08 A1
constexpr uint32_t kDefaultDeviceId = 0x004008A1u;

// 包类型
enum class PktType : uint8_t {
    Request = 'A',  // 地面 → 无人机（命令）
    Reply = 'B',    // 无人机 → 地面（回执 / 上报）
};

// 请求类型码（可扩展；未知码由对端回 kResUnsupported）
enum ReqType : uint8_t {
    kReqHeartbeat = 0x00,
    kReqPing = 0x01,
    kReqGetStatus = 0x02,
    kReqGetVersion = 0x03,
    kReqArm = 0x04,
    kReqDisarm = 0x05,
    kReqMotorTest = 0x06,
    kReqSetParam = 0x10,
    kReqGetParam = 0x11,
    kReqSaveParams = 0x13,  // 空内容（或 [u16 掩码]）→ 写 NVS
    kReqCalibrate = 0x20,
    kReqAltHold = 0x21,
    kReqGetTelemetry = 0x22,  // 空内容 → Telemetry 快照（结构化变量，非文本）
    kReqGetLog = 0x24,        // [u16 sinceSeq] → [u16 nextSeq][条目...]（分页，不传整段文本）
    kReqPairStart = 0x30,     // 首次配对：取挑战（仅 CLI 允许发起）
    kReqPairConfirm = 0x31,   // 首次配对：回挑战 + 交换密钥
    kReqPairStatus = 0x32,    // 查询配对状态

    // 远程 CLI：内容 = 要执行的命令原文（含空格，不含换行），回执与原串口输出逐字节一致
    kReqCliExec = 0x40,
    kReqCliChunk = 0x41,      // 长输出的后续分片帧（回执专用，请求侧不该发）
    kReqCliChunkNack = 0x42,  // 请求补发分片：[u8 片数][u8 序号...]（每片仍带校验与签名）
};

// 远程 CLI 回执内容首字节
enum CliReplyMarker : uint8_t {
    kCliText = 0xFE,     // [0xFE][UTF-8 输出]
    kCliChunked = 0xFF,  // [0xFF][总片数 u16 BE]，随后是若干 0x41 帧 [序号][长度][数据]
};

// 结果码
enum ResultCode : uint8_t {
    kResOk = 0x00,
    kResBadArg = 0x01,
    kResUnsupported = 0x02,
    kResBusy = 0x03,
    kResDenied = 0x04,
    kResInternal = 0x05,
};

const char* reqTypeName(uint8_t code);
const char* resultName(uint8_t code);

// 设备身份（设备 ID + 协议版本字符串）
struct DeviceIdentity {
    uint32_t deviceId = kDefaultDeviceId;
    char protocol[kLenProtocol + 1] = "0000000001";  // 10 个 ASCII 字符
};

// ---------------------------------------------------------------- 帧

struct Frame {
    PktType type = PktType::Request;
    uint32_t deviceId = kDefaultDeviceId;
    char protocol[kLenProtocol + 1] = "0000000001";
    uint16_t requestId = 0;
    uint8_t typeCode = 0;
    uint8_t result = 0;
    std::vector<uint8_t> body;
};

// ---------------------------------------------------------------- 编解码

class Codec {
public:
    Codec();
    void setKey(const uint8_t* key, std::size_t len);
    bool setKeyHex(const std::string& hex);
    void setIdentity(const DeviceIdentity& id) { identity_ = id; }
    const DeviceIdentity& identity() const { return identity_; }

    // 用当前密钥算 HMAC-MD5（配对时做挑战应答，与固件 espnow_link.cpp 的算法一致）
    Digest hmac(const void* data, std::size_t len) const {
        return hmacMd5(key_.data(), key_.size(), data, len);
    }

    // 编码为 250 字节线上帧（内容区不足部分补 0x00）
    void encode(const Frame& frame, uint8_t out[kFrameSize]) const;
    // 校验 + 解析；失败返回 false（out 不被修改）
    bool decode(const uint8_t in[kFrameSize], Frame* out) const;
    // 只做完整性校验（检验 + 签名）
    bool verify(const uint8_t in[kFrameSize]) const;

    // 便于日志：把帧拆成可读文本
    std::string describe(const uint8_t in[kFrameSize]) const;

private:
    bool verifyChecksum(const uint8_t in[kFrameSize]) const;
    bool verifySignature(const uint8_t in[kFrameSize]) const;

    std::array<uint8_t, 16> key_;
    DeviceIdentity identity_;
};

// ---------------------------------------------------------------- 请求 ID 池

// 草稿：请求 ID 0..F，本地记录最近 10 次，保证「每个请求的 ID 不重复」。
class RequestIdPool {
public:
    static constexpr uint16_t kSpace = 16;    // 0x0..0xF
    static constexpr std::size_t kHistory = 10;

    RequestIdPool() = default;
    uint16_t alloc();             // 取一个不在「最近 10 次」也不在途的 ID
    void release(uint16_t id);    // 完成后进历史
    bool isRecent(uint16_t id) const;
    std::string describe() const;

private:
    std::deque<uint16_t> recent_;
    std::vector<uint16_t> inFlight_;
};

// ---------------------------------------------------------------- 回执缓存（无人机侧去重）

// 收到重复请求（同 ID）时不重复执行命令，而是把上次的回执原样再发一遍。
class ReplyCache {
public:
    static constexpr std::size_t kMax = 10;

    void put(uint16_t requestId, const uint8_t frame[kFrameSize]);
    bool get(uint16_t requestId, uint8_t out[kFrameSize]) const;
    std::size_t size() const { return entries_.size(); }
    void clear() { entries_.clear(); }

private:
    struct Entry {
        uint16_t requestId = 0;
        std::array<uint8_t, kFrameSize> data{};
    };
    std::deque<Entry> entries_;
};

// ---------------------------------------------------------------- 流式解帧（带重同步）

// 串口是字节流，250 字节定长帧没有分隔符；靠「包类型 + 校验」在任意偏移处重同步：
// 逐字节滑动，找到第一个能通过 14 字节 MD5 校验的位置，就是帧头。
class FrameParser {
public:
    void feed(const uint8_t* data, std::size_t len);
    bool next(const Codec& codec, uint8_t out[kFrameSize]);
    std::size_t buffered() const { return buf_.size(); }
    uint64_t dropped() const { return dropped_; }
    void reset();

private:
    std::deque<uint8_t> buf_;
    uint64_t dropped_ = 0;
};

}  // namespace el
