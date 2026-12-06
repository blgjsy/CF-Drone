// ============================================================================
// espnow_proto.h —— 无人机侧 ESP-NOW 端点：协议常量与对外入口
// ============================================================================
// 与 PC 端 D:\wrj\CF-Drone\espnow_link\src\protocol.h 严格一致：
//   · 250 字节定长帧，多字节字段一律大端
//   · 校验 = MD5(0..221) 前 7 字节的大写十六进制（14 字符）
//   · 签名 = HMAC-MD5(0..235, key) 前 7 字节的大写十六进制（14 字符）
//   · 内容区 = 4 字节自描述头（类型/结果/长度）+ 最多 200 字节本体
//
// 任何一侧改了偏移或摘要长度，另一侧必须同步 —— 对不上就整帧验签失败。
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace espnow_link {

// ---------------------------------------------------------------- 帧布局
constexpr size_t kFrameSize = 250;
constexpr size_t kOffType = 0;        // 'A' 请求 / 'B' 回执，第 2 字节必须 0x00
constexpr size_t kOffDeviceId = 2;    // 4 字节大端
constexpr size_t kOffProtocol = 6;    // 10 字节 ASCII，右补 '0'
constexpr size_t kLenProtocol = 10;
constexpr size_t kOffRequestId = 16;  // 2 字节大端
constexpr size_t kOffPayload = 18;    // 4 字节头 + 200 字节本体
constexpr size_t kPayloadHeader = 4;
constexpr size_t kMaxBody = 200;
constexpr size_t kOffChecksum = 222;  // 14 字节十六进制文本
constexpr size_t kOffSignature = 236; // 14 字节十六进制文本
constexpr size_t kLenCheckText = 14;
constexpr size_t kChecksumCover = 222;
constexpr size_t kSignatureCover = 236;

constexpr uint8_t kPktRequest = 'A';
constexpr uint8_t kPktReply = 'B';
constexpr char kProtocolId[kLenProtocol + 1] = "0000000001";

// ---------------------------------------------------------------- 类型码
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
    kReqSaveParams = 0x13,
    kReqCalibrate = 0x20,
    kReqAltHold = 0x21,
    kReqGetTelemetry = 0x22,
    kReqGetLog = 0x24,
    kReqPairStart = 0x30,
    kReqPairConfirm = 0x31,
    kReqPairStatus = 0x32,

    // 远程 CLI：把串口命令原样送上来执行，输出按「一帧装得下就原文、装不下就分片推送」回
    kReqCliExec = 0x40,
    kReqCliChunk = 0x41,      // 长输出分片（回执侧发）
    kReqCliChunkNack = 0x42,  // 电脑请求补发分片：[u8 片数][u8 序号...]
};

enum ResultCode : uint8_t {
    kResOk = 0,
    kResBadArg = 1,
    kResUnsupported = 2,
    kResBusy = 3,
    kResDenied = 4,
    kResInternal = 5,
};

// 远程 CLI 回执内容的第一个字节：区分「原文」与「分片说明」
enum CliReplyMarker {
    kCliText = 0xFE,    // 后面跟完整输出（UTF-8 原样，长度 = 内容长度 - 1）
    kCliChunked = 0xFF, // 后面跟 [总片数 BE16]，输出由若干 0x41 帧随后推送
};

// 遥测体的状态位（与 PC 端 telemetry.h 的 TelemetryFlag 一一对应）
enum TeleFlag : uint16_t {
    kTeleArmed = 0x0001,
    kTeleImuOk = 0x0002,
    kTeleBaroOk = 0x0004,
    kTeleMagOk = 0x0008,
    kTeleTofOk = 0x0010,
    kTeleFlowOk = 0x0020,
    kTeleExtRcOk = 0x0040,
    kTeleAltHold = 0x0080,
    kTeleMotorTest = 0x0100,
    kTeleWebClient = 0x0200,
    kTeleFailsafe = 0x0400,
    kTeleLowBattery = 0x0800,
};

constexpr size_t kTelemetrySize = 95;   // v2：多了气压/温度/磁三轴/光流质量

// ---------------------------------------------------------------- 对外入口
// setup() 里调用一次（WiFi 热点启动之后）；失败返回 false，主循环照常跑。
bool begin();

// loop() 里每次调用：收取队列里的帧、派发、回执。非阻塞。
void update();

// CLI / 启动日志用的状态摘要
void printInfo();

// 改链路密钥（8..32 字节可打印 ASCII），立即写 NVS；两端必须一致
bool setPairKey(const char* key, size_t len);

}  // namespace espnow_link
