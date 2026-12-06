// ============================================================================
// espnow_link.cpp —— 无人机侧 ESP-NOW 端点（250 字节协议的另一端）
// ============================================================================
// 职责划分（与 PC 端 D:\wrj\CF-Drone\espnow_link 配套）：
//   · 收帧在 WiFi 任务里的回调完成：只做长度/类型粗筛 + 入队，绝不在回调里动飞控状态
//   · 真正的校验、派发、回执都在主循环（espnow_link::update）里做，和控制循环同一个任务，
//     因此 arm/disarm/motor/参数这些操作不需要额外的跨任务锁
//   · 链路只传「变量」：回执里没有中文排版，单位/小数位由 PC 端本地补
//
// 安全约定：
//   · 读类命令（心跳/PING/状态/版本/读参数/遥测/配对查询）任何链路都能用
//   · 有副作用的命令（解锁/上锁/电机测试/写参数/存 NVS/校准/定高）必须已配对
//   · 同请求 ID 只执行一次：命中最近 10 条回执缓存就直接回放，避免重发把命令做两遍
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>          // drone_types.h 里 onWsEvent 的原型要用 AwsEventType
#include <ESPAsyncWebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_random.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "drone_types.h"
#include "espnow_proto.h"
#include "md5.h"

// cli.ino 提供：输出流（默认 &Serial）与「按串口完全相同的语法执行一条命令」
extern Print* g_cli_out;
bool cliRunCommand(const char* line);

namespace {
// 远程 CLI 的输出捕获器：接管 g_cli_out 后，CLI 的全部打印都落到这块内存里，
// 再决定是整段塞进一帧回执，还是切成若干 0x41 帧推送。
class CapturePrint : public Print {
   public:
    char* buf = nullptr;
    size_t capacity = 0;
    size_t length = 0;

    size_t write(uint8_t c) override {
        if (buf != nullptr && length < capacity) buf[length++] = (char)c;
        return 1;
    }
    size_t write(const uint8_t* data, size_t n) override {
        const size_t room = (capacity > length) ? (capacity - length) : 0;
        const size_t take = (n < room) ? n : room;
        if (buf != nullptr && take > 0) {
            memcpy(buf + length, data, take);
            length += take;
        }
        return take;
    }
};
}  // namespace

namespace espnow_link {
namespace {

// ---------------------------------------------------------------- 运行参数
constexpr size_t kMaxKeyLen = 32;
constexpr size_t kReplyCacheCount = 10;
constexpr size_t kRxQueueDepth = 4;
constexpr uint32_t kChallengeValidMs = 30000;

char kDefaultKey[] = "CF-Drone-EL-2026";

// ---------------------------------------------------------------- 运行状态
bool s_started = false;
QueueHandle_t s_rxQueue = nullptr;

constexpr size_t kKeyBytes = 16;   // 两端都按 16 字节定长使用（PC 端 Codec 是 16 字节缓冲，短了补 0）
char s_key[kMaxKeyLen + 1] = {0};  // 共享密钥（ASCII 原文，仅用于显示/保存）
uint8_t s_keyBytes[kKeyBytes] = {0};
bool s_paired = false;
uint8_t s_peerMac[6] = {0};

uint8_t s_challenge[8] = {0};
bool s_challengeValid = false;
uint32_t s_challengeMs = 0;

// 远程 CLI：命令执行后的输出先落这里，一帧装不下就切成 0x41 帧推送
constexpr size_t kCliBufSize = 1600;
char s_cliBuf[kCliBufSize];
size_t s_cliLen = 0;
bool s_chunkPending = false;

// 补发用：上一次长输出的原文、它的请求帧（复用 requestId/身份字段）、以及要补的片号
uint8_t s_lastCliReq[kFrameSize];
uint8_t s_lastChunkBuf[kCliBufSize];
size_t s_lastChunkLen = 0;
bool s_lastChunkValid = false;
uint8_t s_resendSeqs[16];
size_t s_resendCount = 0;

struct ReplySlot {
    bool valid;
    uint16_t requestId;
    uint8_t raw[kFrameSize];
};
ReplySlot s_cache[kReplyCacheCount] = {};
size_t s_cacheNext = 0;

struct RxItem {
    uint8_t mac[6];
    uint8_t frame[kFrameSize];
};

uint16_t s_failsafeCount = 0;
uint8_t s_lastFs = FS_NONE;

uint32_t s_rxFrames = 0;
uint32_t s_txFrames = 0;
uint32_t s_badFrames = 0;
uint32_t s_replays = 0;
uint32_t s_denied = 0;

// ---------------------------------------------------------------- 小工具
inline uint16_t getBE16(const uint8_t* p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }
inline void putBE16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)(v & 0xFF); }
inline uint32_t getBE32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
inline void putBE32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)(v & 0xFF);
}
// 本体里的浮点统一小端（ESP32 原生就是小端，直接 memcpy）
inline float getF32LE(const uint8_t* p) { float v = 0.0f; memcpy(&v, p, 4); return v; }
inline void putF32LE(uint8_t* p, float v) { memcpy(p, &v, 4); }

void digestToHex(const el::Digest& digest, char* out) {
    static const char kHex[] = "0123456789ABCDEF";
    for (size_t i = 0; i < 7; ++i) {
        out[2 * i] = kHex[(digest[i] >> 4) & 0x0F];
        out[2 * i + 1] = kHex[digest[i] & 0x0F];
    }
    out[kLenCheckText] = '\0';
}

size_t setText(uint8_t* body, const char* text) {
    if (text == nullptr) return 0;
    size_t n = strlen(text);
    if (n > kMaxBody) n = kMaxBody;
    memcpy(body, text, n);
    return n;
}

// ---------------------------------------------------------------- 配对状态
// 密钥按 16 字节定长使用：短口令右补 0，与 PC 端 Codec 的 16 字节缓冲对齐。
void rebuildKeyBytes() {
    memset(s_keyBytes, 0, sizeof(s_keyBytes));
    const size_t n = strlen(s_key);
    memcpy(s_keyBytes, s_key, n < kKeyBytes ? n : kKeyBytes);
}

void loadPairingState() {
    snprintf(s_key, sizeof(s_key), "%s", kDefaultKey);
    Preferences prefs;
    if (!prefs.begin("espnow", true)) return;
    s_paired = prefs.getBool("paired", false);
    const size_t n = prefs.getBytes("peer", s_peerMac, sizeof(s_peerMac));
    String key = prefs.getString("key", "");
    prefs.end();
    if (n != sizeof(s_peerMac)) s_paired = false;
    if (key.length() >= 8 && key.length() <= kKeyBytes) {
        snprintf(s_key, sizeof(s_key), "%s", key.c_str());
    }
    rebuildKeyBytes();
}

void savePairingState() {
    Preferences prefs;
    if (!prefs.begin("espnow", false)) return;
    prefs.putBool("paired", s_paired);
    prefs.putBytes("peer", s_peerMac, sizeof(s_peerMac));
    prefs.putString("key", s_key);
    prefs.end();
}

// ---------------------------------------------------------------- 帧校验/构造
bool frameValid(const uint8_t* frame) {
    if (frame[kOffType] != kPktRequest || frame[kOffType + 1] != 0x00) return false;
    if (memcmp(frame + kOffProtocol, kProtocolId, kLenProtocol) != 0) return false;
    char hex[kLenCheckText + 1];
    digestToHex(el::md5(frame, kChecksumCover), hex);
    if (memcmp(frame + kOffChecksum, hex, kLenCheckText) != 0) return false;
    digestToHex(el::hmacMd5(s_keyBytes, kKeyBytes, frame, kSignatureCover), hex);
    return memcmp(frame + kOffSignature, hex, kLenCheckText) == 0;
}

void buildReply(const uint8_t* req, uint8_t typeCode, uint8_t result, const uint8_t* body,
                size_t bodyLen, uint8_t* out) {
    memset(out, 0, kFrameSize);
    out[kOffType] = kPktReply;
    out[kOffType + 1] = 0x00;
    memcpy(out + kOffDeviceId, req + kOffDeviceId, 4);       // 回显请求方的身份字段
    memcpy(out + kOffProtocol, req + kOffProtocol, kLenProtocol);
    memcpy(out + kOffRequestId, req + kOffRequestId, 2);
    out[kOffPayload] = typeCode;
    out[kOffPayload + 1] = result;
    if (bodyLen > kMaxBody) bodyLen = kMaxBody;
    putBE16(out + kOffPayload + 2, (uint16_t)bodyLen);
    if (bodyLen > 0 && body != nullptr) memcpy(out + kOffPayload + kPayloadHeader, body, bodyLen);

    char hex[kLenCheckText + 1];
    digestToHex(el::md5(out, kChecksumCover), hex);
    memcpy(out + kOffChecksum, hex, kLenCheckText);
    digestToHex(el::hmacMd5(s_keyBytes, kKeyBytes, out, kSignatureCover), hex);
    memcpy(out + kOffSignature, hex, kLenCheckText);
}

bool ensurePeer(const uint8_t* mac) {
    if (esp_now_is_peer_exist(mac)) return true;
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, mac, sizeof(peer.peer_addr));
    peer.channel = 0;  // 0 = 跟随当前信道
    peer.encrypt = false;
    return esp_now_add_peer(&peer) == ESP_OK;
}

bool sendFrame(const uint8_t* mac, const uint8_t* frame) {
    if (!ensurePeer(mac)) return false;
    if (esp_now_send(mac, frame, kFrameSize) != ESP_OK) return false;
    ++s_txFrames;
    return true;
}

void storeCache(uint16_t requestId, const uint8_t* frame) {
    ReplySlot& slot = s_cache[s_cacheNext];
    s_cacheNext = (s_cacheNext + 1) % kReplyCacheCount;
    slot.requestId = requestId;
    slot.valid = true;
    memcpy(slot.raw, frame, kFrameSize);
}

bool lookupCache(uint16_t requestId, const uint8_t** out) {
    for (size_t i = 0; i < kReplyCacheCount; ++i) {
        if (s_cache[i].valid && s_cache[i].requestId == requestId) {
            *out = s_cache[i].raw;
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------- 参数表
// 与 PC 端 params.cpp 的 22 项一一对应：ID / 范围 / 名字都不许单独改一侧。
enum ParamKind : uint8_t {
    kPkConfig = 0,   // 走 applyConfigValue(key, "值")
    kPkPid = 1,      // 走 applyPidTuning(tag, kp, ki, kd)，sub 指定覆盖哪一项
    kPkAltHold = 2,  // 直接写 g_ah_*（saveTunings 会一起落盘）
};

struct ParamDef {
    uint16_t id;
    uint8_t kind;
    uint8_t sub;
    const char* key;
    float minValue;
    float maxValue;
};

const ParamDef kParams[] = {
    {0x0101, kPkConfig, 0, "MAX_ANGLE", 5.0f, 80.0f},
    {0x0102, kPkConfig, 0, "MAX_YAW_RATE", 10.0f, 720.0f},
    {0x0103, kPkConfig, 0, "TILT_DISARM", 30.0f, 120.0f},
    {0x0104, kPkConfig, 0, "CMD_TIMEOUT", 50.0f, 2000.0f},
    {0x0105, kPkConfig, 0, "TELEM_MS", 10.0f, 1000.0f},
    {0x0106, kPkConfig, 0, "TORQUE_MIN", 0.0f, 1.0f},
    {0x0107, kPkConfig, 0, "TORQUE_SLOPE", 0.0f, 10.0f},
    {0x0108, kPkConfig, 0, "RC_PRIORITY", 0.0f, 1.0f},
    {0x0109, kPkConfig, 0, "DEBUG", 0.0f, 1.0f},

    {0x0201, kPkPid, 0, "ANGLE", 0.0f, 50.0f},
    {0x0202, kPkPid, 1, "ANGLE", 0.0f, 10.0f},
    {0x0203, kPkPid, 2, "ANGLE", 0.0f, 10.0f},
    {0x0211, kPkPid, 0, "RATE", 0.0f, 5.0f},
    {0x0212, kPkPid, 1, "RATE", 0.0f, 5.0f},
    {0x0213, kPkPid, 2, "RATE", 0.0f, 0.01f},
    {0x0221, kPkPid, 0, "YAW", 0.0f, 5.0f},
    {0x0222, kPkPid, 1, "YAW", 0.0f, 5.0f},
    {0x0223, kPkPid, 2, "YAW", 0.0f, 5.0f},

    {0x0301, kPkAltHold, 0, "AH_KP", 0.0f, 5.0f},
    {0x0302, kPkAltHold, 1, "AH_KI", 0.0f, 5.0f},
    {0x0303, kPkAltHold, 2, "AH_KD", 0.0f, 5.0f},
    {0x0304, kPkAltHold, 3, "AH_MAX_CORR", 0.0f, 1.0f},
};
constexpr size_t kParamCount = sizeof(kParams) / sizeof(kParams[0]);

int findParamIndex(uint16_t id) {
    for (size_t i = 0; i < kParamCount; ++i) {
        if (kParams[i].id == id) return (int)i;
    }
    return -1;
}

float readParamValue(const ParamDef& p) {
    if (p.kind == kPkConfig) {
        if (strcmp(p.key, "MAX_ANGLE") == 0) return g_config.max_angle_deg;
        if (strcmp(p.key, "MAX_YAW_RATE") == 0) return g_config.max_yaw_rate_dps;
        if (strcmp(p.key, "TILT_DISARM") == 0) return g_config.tilt_disarm_deg;
        if (strcmp(p.key, "CMD_TIMEOUT") == 0) return (float)g_config.cmd_timeout_ms;
        if (strcmp(p.key, "TELEM_MS") == 0) return (float)g_config.telem_period_ms;
        if (strcmp(p.key, "TORQUE_MIN") == 0) return g_config.torque_scale_min;
        if (strcmp(p.key, "TORQUE_SLOPE") == 0) return g_config.torque_scale_slope;
        if (strcmp(p.key, "RC_PRIORITY") == 0) return (float)g_config.rc_priority;
        if (strcmp(p.key, "DEBUG") == 0) return (float)g_config.debug_mode;
        return 0.0f;
    }
    if (p.kind == kPkPid) {
        const PidTriplet* t = &g_tunings.angle;
        if (strcmp(p.key, "RATE") == 0) t = &g_tunings.rate;
        else if (strcmp(p.key, "YAW") == 0) t = &g_tunings.yaw;
        if (p.sub == 0) return t->kp;
        if (p.sub == 1) return t->ki;
        return t->kd;
    }
    switch (p.sub) {
        case 0: return g_ah_kp;
        case 1: return g_ah_ki;
        case 2: return g_ah_kd;
        default: return g_ah_max_corr;
    }
}

bool writeParamValue(const ParamDef& p, float value) {
    // 先按 PC 端同一张表做范围检查：越界一律拒绝，不做静默截断
    if (!(value >= p.minValue && value <= p.maxValue)) return false;

    if (p.kind == kPkConfig) {
        char text[24];
        snprintf(text, sizeof(text), "%g", (double)value);
        return applyConfigValue(p.key, text);
    }
    if (p.kind == kPkPid) {
        Tunings t = g_tunings;  // 拷贝一份，改单项后整组下发（applyPidTuning 只收三件套）
        PidTriplet* tp = &t.angle;
        if (strcmp(p.key, "RATE") == 0) tp = &t.rate;
        else if (strcmp(p.key, "YAW") == 0) tp = &t.yaw;
        if (p.sub == 0) tp->kp = value;
        else if (p.sub == 1) tp->ki = value;
        else tp->kd = value;
        return applyPidTuning(p.key, tp->kp, tp->ki, tp->kd);
    }
    switch (p.sub) {
        case 0: g_ah_kp = value; break;
        case 1: g_ah_ki = value; break;
        case 2: g_ah_kd = value; break;
        default: g_ah_max_corr = value; break;
    }
    return true;
}

// ---------------------------------------------------------------- 遥测
float fusedAltM() {
    if (g_sensors.tof_ok && g_sensors.tof_m > 0.03f && g_sensors.tof_m < kAhTofMaxM) {
        return g_sensors.tof_m;
    }
    if (g_sensors.baro_ok && isfinite(g_sensors.baro_alt_m)) return g_sensors.baro_alt_m;
    return 0.0f;
}

uint8_t teleFilterCode() {
    switch (g_filter_mode) {
        case FILTER_COMP: return 0;      // PC：0 互补
        case FILTER_MAHONY: return 1;    // PC：1 Mahony
        case FILTER_MADGWICK: return 2;  // PC：2 Madgwick
        default: return 1;
    }
}

uint8_t teleRcSourceCode() {
    switch (g_rc_source) {
        case RC_SRC_EXT: return 1;  // PC：1 实体遥控
        case RC_SRC_WEB: return 2;  // PC：2 上位机
        default: return 0;
    }
}

size_t buildTelemetry(uint8_t* out) {
    const uint32_t now = millis();

    uint16_t flags = 0;
    if (g_armed) flags |= kTeleArmed;
    if (g_imu_last_ok_ms != 0 && (now - g_imu_last_ok_ms) < 500) flags |= kTeleImuOk;
    if (g_sensors.baro_ok) flags |= kTeleBaroOk;
    if (g_sensors.mag_ok) flags |= kTeleMagOk;
    if (g_sensors.tof_ok) flags |= kTeleTofOk;
    if (g_sensors.flow_ok) flags |= kTeleFlowOk;
    if (g_sensors.ext_rc_ok || rcExtActive()) flags |= kTeleExtRcOk;
    if (altHoldEngaged()) flags |= kTeleAltHold;
    if (g_motor_test.active) flags |= kTeleMotorTest;
    if (wsControllerId() != 0) flags |= kTeleWebClient;
    if (g_last_fs != FS_NONE) flags |= kTeleFailsafe;
    if (voltageAlertLevel() > 0) flags |= kTeleLowBattery;

    const RcCommand rc = getRcCommand();
    const float vbatt = readVbatt();
    int loopUs = (int)(g_control_dt * 1000000.0f);
    if (loopUs < 0) loopUs = 0;
    if (loopUs > 65535) loopUs = 65535;
    uint32_t imuAge = (g_imu_last_ok_ms == 0) ? 65535u : (now - g_imu_last_ok_ms);
    if (imuAge > 65535u) imuAge = 65535u;
    int throttle = (int)(rc.throttle * 1000.0f + 0.5f);
    if (throttle < 0) throttle = 0;
    if (throttle > 1000) throttle = 1000;

    size_t o = 0;
    auto u8 = [&out, &o](uint8_t v) { out[o++] = v; };
    auto u16 = [&out, &o](uint16_t v) {
        out[o] = (uint8_t)(v & 0xFF);
        out[o + 1] = (uint8_t)(v >> 8);
        o += 2;
    };
    auto u32 = [&out, &o](uint32_t v) { memcpy(out + o, &v, 4); o += 4; };
    auto f32 = [&out, &o](float v) { memcpy(out + o, &v, 4); o += 4; };

    u16(flags);
    u8(altHoldEngaged() ? 1 : 0);
    u8(g_last_fs);
    u8(teleRcSourceCode());
    u8(teleFilterCode());
    u32(now / 1000u);
    u16((uint16_t)loopUs);

    f32(g_roll_deg);
    f32(g_pitch_deg);
    f32(g_yaw_deg);
    f32(g_last_imu.gx_dps);
    f32(g_last_imu.gy_dps);
    f32(g_last_imu.gz_dps);
    f32(isfinite(vbatt) ? vbatt : 0.0f);
    f32(fusedAltM());
    f32(isfinite(g_sensors.baro_alt_m) ? g_sensors.baro_alt_m : 0.0f);
    f32(isfinite(g_sensors.tof_m) ? g_sensors.tof_m : 0.0f);
    f32(isfinite(g_sensors.mag_heading_deg) ? g_sensors.mag_heading_deg : 0.0f);
    f32(isfinite(g_sensors.flow_vx_ms) ? g_sensors.flow_vx_ms : 0.0f);
    f32(isfinite(g_sensors.flow_vy_ms) ? g_sensors.flow_vy_ms : 0.0f);

    u16((uint16_t)throttle);
    for (int i = 0; i < 4; ++i) {
        int v = (int)(g_motor_last[i] * 1000.0f + 0.5f);
        if (v < 0) v = 0;
        if (v > 1000) v = 1000;
        u16((uint16_t)v);
    }
    u16((uint16_t)(ESP.getFreeHeap() / 1024));
    u16((uint16_t)imuAge);
    u16(s_failsafeCount);

    // v2 追加：传感器原始量（PC 端 decode 按长度判断，旧版仍能读）
    f32(isfinite(g_sensors.baro_pressure_pa) ? g_sensors.baro_pressure_pa : 0.0f);
    f32(isfinite(g_sensors.baro_temp_c) ? g_sensors.baro_temp_c : 0.0f);
    int16_t mx = g_sensors.mag_x, my = g_sensors.mag_y, mz = g_sensors.mag_z;
    u16((uint16_t)mx);
    u16((uint16_t)my);
    u16((uint16_t)mz);
    float q = isfinite(g_sensors.flow_quality) ? g_sensors.flow_quality : 0.0f;
    if (q < 0) q = 0;
    if (q > 255) q = 255;
    u8((uint8_t)q);

    return o;  // 必须等于 kTelemetrySize（v2 = 95）
}

// ---------------------------------------------------------------- 命令派发
bool requiresPairing(uint8_t typeCode) {
    switch (typeCode) {
        case kReqArm:
        case kReqDisarm:
        case kReqMotorTest:
        case kReqSetParam:
        case kReqSaveParams:
        case kReqCalibrate:
        case kReqAltHold:
            return true;
        default:
            return false;
    }
}

void handleGetParam(const uint8_t* body, size_t bodyLen, uint8_t* out, size_t* outLen,
                    uint8_t* result) {
    *result = kResOk;
    if (bodyLen >= 4) {
        // 分页：起始索引 + 本页最多条数
        const uint16_t begin = getBE16(body);
        uint16_t maxCount = getBE16(body + 2);
        if (maxCount == 0) maxCount = 30;
        if (begin >= kParamCount) {
            putBE16(out, begin);
            putBE16(out + 2, 0);  // 空页 = 翻到底的信号
            *outLen = 4;
            return;
        }
        uint16_t count = 0;
        size_t o = 4;
        for (uint16_t i = begin; i < kParamCount && count < maxCount; ++i, ++count) {
            putBE16(out + o, kParams[i].id);
            putF32LE(out + o + 2, readParamValue(kParams[i]));
            o += 6;
        }
        putBE16(out, begin);
        putBE16(out + 2, count);
        *outLen = o;
        return;
    }
    // 单读：2 字节参数 ID
    uint16_t id = bodyLen >= 2 ? getBE16(body) : 0;
    const int idx = findParamIndex(id);
    if (idx < 0) {
        putBE16(out, 0);
        putBE16(out + 2, 0);
        *outLen = 4;
        *result = kResBadArg;
        return;
    }
    putBE16(out, (uint16_t)idx);
    putBE16(out + 2, 1);
    putBE16(out + 4, id);
    putF32LE(out + 6, readParamValue(kParams[idx]));
    *outLen = 10;
}

void handleSetParam(const uint8_t* body, size_t bodyLen, uint8_t* out, size_t* outLen,
                    uint8_t* result) {
    uint16_t applied = 0;
    uint16_t rejected = 0;
    size_t i = 0;
    while (i + 6 <= bodyLen) {
        const uint16_t id = getBE16(body + i);
        const float value = getF32LE(body + i + 4);
        const int idx = findParamIndex(id);
        if (idx >= 0 && isfinite(value) && writeParamValue(kParams[idx], value)) {
            ++applied;
        } else {
            ++rejected;
        }
        i += 6;
    }
    if (i < bodyLen) ++rejected;  // 尾巴不足一个条目也算一笔失败
    putBE16(out, applied);
    putBE16(out + 2, rejected);
    *outLen = 4;
    *result = (applied > 0) ? kResOk : kResBadArg;
}

void handlePairConfirm(const uint8_t* body, size_t bodyLen, const uint8_t* mac, uint8_t* out,
                       size_t* outLen, uint8_t* result) {
    (void)out;
    *outLen = 0;
    if (bodyLen < 16) {
        *result = kResBadArg;
        return;
    }
    const uint8_t* challenge = body;
    const uint8_t* proof = body + 8;
    if (s_challengeValid && memcmp(challenge, s_challenge, 8) != 0) {
        *result = kResDenied;  // 挑战对不上：可能过期或不是本机发出的
        return;
    }
    const el::Digest expected =
        el::hmacMd5(s_keyBytes, kKeyBytes, challenge, 8);
    if (memcmp(expected.data(), proof, 8) != 0) {
        *result = kResDenied;
        return;
    }
    memcpy(s_peerMac, mac, sizeof(s_peerMac));
    s_paired = true;
    s_challengeValid = false;
    savePairingState();
    *result = kResOk;
    Serial.printf("[espnow] 配对成功：%02X:%02X:%02X:%02X:%02X:%02X\n", s_peerMac[0], s_peerMac[1],
                  s_peerMac[2], s_peerMac[3], s_peerMac[4], s_peerMac[5]);
}

void handleRequest(const uint8_t* req, const uint8_t* body, size_t bodyLen, const uint8_t* mac,
                   uint8_t* out, size_t* outLen, uint8_t* result) {
    const uint8_t typeCode = req[kOffPayload];
    *outLen = 0;
    *result = kResOk;

    switch (typeCode) {
        case kReqHeartbeat:
            return;
        case kReqPing: {
            putBE32(out, millis());
            *outLen = 4;
            return;
        }
        case kReqGetStatus: {
            const RcCommand rc = getRcCommand();
            const float vb = readVbatt();
            *outLen = (size_t)snprintf(
                (char*)out, kMaxBody, "armed=%u fs=%u up=%lus v=%.2fV alt=%.2fm thr=%d fail=%u",
                g_armed ? 1u : 0u, (unsigned)g_last_fs, (unsigned long)(millis() / 1000u),
                (double)(isfinite(vb) ? vb : 0.0f), (double)fusedAltM(),
                (int)(rc.throttle * 1000.0f), (unsigned)s_failsafeCount);
            return;
        }
        case kReqGetVersion:
            *outLen = setText(out, "v1.3-fk espnow");
            return;
        case kReqArm: {
            const RcCommand rc = getRcCommand();
            g_cli_arm_request = true;
            if (forceArmNow("ESP-NOW arm")) {
                *outLen = setText(out, "ARMED");
            } else {
                *result = kResDenied;
                *outLen = setText(out, armBlockReason(rc));
            }
            return;
        }
        case kReqDisarm:
            g_cli_arm_request = false;
            if (g_armed) forceDisarmNow("ESP-NOW disarm");
            *outLen = setText(out, "DISARMED");
            return;
        case kReqMotorTest: {
            if (bodyLen < 5) {
                *result = kResBadArg;
                *outLen = setText(out, "需要 5 字节：电机号/油门/时长");
                return;
            }
            const uint8_t index = body[0];
            const float throttle = (float)getBE16(body + 1) / 1000.0f;
            const uint16_t ms = getBE16(body + 3);
            if (index > 3) {
                *result = kResBadArg;
                *outLen = setText(out, "电机号只能是 0..3");
                return;
            }
            if (!startMotorTest(index, throttle, ms)) {
                *result = kResDenied;
                *outLen = setText(out, "电机测试被拒（电机输出不可用或油门为 0）");
                return;
            }
            *outLen = setText(out, "MOTOR TEST");
            return;
        }
        case kReqGetParam:
            handleGetParam(body, bodyLen, out, outLen, result);
            return;
        case kReqSetParam:
            handleSetParam(body, bodyLen, out, outLen, result);
            return;
        case kReqSaveParams:
            saveTunings();
            *outLen = setText(out, "SAVED");
            return;
        case kReqCalibrate: {
            const uint8_t what = bodyLen >= 1 ? body[0] : 0;
            if (what == 1) {
                requestCalibration(CAL_REQ_LEVEL);
                *outLen = setText(out, "CAL LEVEL");
            } else if (what == 2) {
                requestCalibration(CAL_REQ_GYRO);
                *outLen = setText(out, "CAL GYRO");
            } else {
                *result = kResBadArg;
                *outLen = setText(out, "校准类型：1=水平 2=陀螺");
            }
            return;
        }
        case kReqAltHold: {
            const bool on = bodyLen >= 1 && body[0] != 0;
            if (!altHoldRequest(on)) {
                *result = kResDenied;
                *outLen = setText(out, "定高被拒（未解锁或无可用高度源）");
                return;
            }
            *outLen = setText(out, on ? "ALT HOLD ON" : "ALT HOLD OFF");
            return;
        }
        case kReqGetTelemetry:
            *outLen = buildTelemetry(out);
            if (*outLen != kTelemetrySize) *result = kResInternal;
            return;
        case kReqGetLog:
            *result = kResUnsupported;
            *outLen = setText(out, "日志不通过链路传输（用串口 CLI 的 log）");
            return;
        case kReqPairStart: {
            for (int i = 0; i < 8; i += 4) {
                const uint32_t r = esp_random();
                memcpy(s_challenge + i, &r, 4);
            }
            s_challengeValid = true;
            s_challengeMs = millis();
            memcpy(out, s_challenge, 8);
            *outLen = 8;
            return;
        }
        case kReqPairConfirm:
            handlePairConfirm(body, bodyLen, mac, out, outLen, result);
            return;
        case kReqPairStatus:
            out[0] = s_paired ? 1 : 0;
            out[1] = strlen(s_key) >= 8 ? 1 : 0;
            *outLen = 2;
            return;
        case kReqCliChunkNack: {
            if (!s_lastChunkValid) {
                *result = kResBadArg;
                *outLen = setText(out, "没有可补发的分片");
                return;
            }
            size_t cnt = (bodyLen > 0) ? body[0] : 0;
            if (cnt > sizeof(s_resendSeqs)) cnt = sizeof(s_resendSeqs);
            if (bodyLen < cnt + 1) cnt = bodyLen > 0 ? bodyLen - 1 : 0;
            s_resendCount = 0;
            for (size_t i = 0; i < cnt; ++i) s_resendSeqs[s_resendCount++] = body[1 + i];
            *result = kResOk;
            *outLen = setText(out, "R");
            return;
        }
        case kReqCliExec: {
            // 内容就是串口命令行里会敲的那一行（不含回车），语法完全一致
            size_t n = bodyLen;
            if (n == 0) {
                *result = kResBadArg;
                *outLen = setText(out, "命令为空");
                return;
            }
            char cmd[129];
            if (n > sizeof(cmd) - 1) n = sizeof(cmd) - 1;
            memcpy(cmd, body, n);
            cmd[n] = '\0';
            while (n > 0 && (cmd[n - 1] == ' ' || cmd[n - 1] == '\t')) cmd[--n] = '\0';
            if (n == 0) {
                *result = kResBadArg;
                *outLen = setText(out, "命令为空");
                return;
            }

            CapturePrint cap;
            cap.buf = s_cliBuf;
            cap.capacity = kCliBufSize;
            cap.length = 0;
            Print* saved = g_cli_out;
            g_cli_out = &cap;
            cliRunCommand(cmd);
            g_cli_out = saved;
            s_cliLen = cap.length;

            // 一帧装得下就原文回（FE + 文本），装不下就走分片（FF + 片数，随后 0x41 帧）
            const size_t rawSpace = kMaxBody - 1;
            if (s_cliLen <= rawSpace) {
                out[0] = kCliText;
                memcpy(out + 1, s_cliBuf, s_cliLen);
                *outLen = s_cliLen + 1;
                s_chunkPending = false;
                return;
            }
            const size_t chunkData = kMaxBody - 2;  // [序号][长度][数据]
            const size_t frames = (s_cliLen + chunkData - 1) / chunkData;
            out[0] = kCliChunked;
            out[1] = (uint8_t)(frames >> 8);
            out[2] = (uint8_t)(frames & 0xFF);
            *outLen = 3;
            s_chunkPending = true;
            return;
        }
        default:
            *result = kResUnsupported;
            *outLen = setText(out, "未实现的请求类型");
            return;
    }
}

void processFrame(const uint8_t* mac, const uint8_t* frame) {
    ++s_rxFrames;
    if (!frameValid(frame)) {
        ++s_badFrames;
        return;
    }

    const uint16_t requestId = getBE16(frame + kOffRequestId);

    // 重发去重：同一请求 ID 只执行一次，重复的直接回放上次回执
    const uint8_t* cached = nullptr;
    if (lookupCache(requestId, &cached)) {
        sendFrame(mac, cached);
        ++s_replays;
        return;
    }

    const uint8_t typeCode = frame[kOffPayload];
    const size_t bodyLen = getBE16(frame + kOffPayload + 2) > kMaxBody
                               ? kMaxBody
                               : (size_t)getBE16(frame + kOffPayload + 2);
    const uint8_t* body = frame + kOffPayload + kPayloadHeader;

    uint8_t outBody[kMaxBody];
    size_t outLen = 0;
    uint8_t result = kResOk;

    if (requiresPairing(typeCode) && !s_paired) {
        ++s_denied;
        result = kResDenied;
        outLen = setText(outBody, "未配对：先在串口命令行执行 pair start / pair confirm");
    } else {
        handleRequest(frame, body, bodyLen, mac, outBody, &outLen, &result);
    }

    uint8_t reply[kFrameSize];
    buildReply(frame, typeCode, result, outBody, outLen, reply);
    if (sendFrame(mac, reply)) storeCache(requestId, reply);

    // 远程 CLI 的长输出：回执先告诉电脑有几片，紧接着把片子推过去
    if (s_chunkPending) {
        s_chunkPending = false;
        const size_t chunkData = kMaxBody - 2;
        const size_t frames = (s_cliLen + chunkData - 1) / chunkData;
        // 存一份原文和请求帧：电脑缺片时会发 0x42 回来，只补它没收到的那几片
        if (s_cliLen <= sizeof(s_lastChunkBuf)) {
            memcpy(s_lastChunkBuf, s_cliBuf, s_cliLen);
            s_lastChunkLen = s_cliLen;
            memcpy(s_lastCliReq, frame, kFrameSize);
            s_lastChunkValid = true;
        }
        for (size_t i = 0; i < frames; ++i) {
            const size_t off = i * chunkData;
            const size_t take = (s_cliLen - off < chunkData) ? (s_cliLen - off) : chunkData;
            uint8_t chunkBody[kMaxBody];
            chunkBody[0] = (uint8_t)i;
            chunkBody[1] = (uint8_t)take;
            memcpy(chunkBody + 2, s_cliBuf + off, take);
            uint8_t chunkFrame[kFrameSize];
            buildReply(frame, kReqCliChunk, kResOk, chunkBody, take + 2, chunkFrame);
            sendFrame(mac, chunkFrame);
            delay(1);  // 少量间隔，别把发送队列一口气灌满
        }
        s_cliLen = 0;
    }

    // 电脑说「这几片没收到」：只重发那几片，其余不重复占用射频
    if (s_resendCount > 0) {
        const size_t chunkData = kMaxBody - 2;
        const size_t frames = (s_lastChunkLen + chunkData - 1) / chunkData;
        for (size_t k = 0; k < s_resendCount; ++k) {
            const size_t i = s_resendSeqs[k];
            if (i >= frames) continue;
            const size_t off = i * chunkData;
            const size_t take = (s_lastChunkLen - off < chunkData) ? (s_lastChunkLen - off) : chunkData;
            uint8_t chunkBody[kMaxBody];
            chunkBody[0] = (uint8_t)i;
            chunkBody[1] = (uint8_t)take;
            memcpy(chunkBody + 2, s_lastChunkBuf + off, take);
            uint8_t chunkFrame[kFrameSize];
            buildReply(s_lastCliReq, kReqCliChunk, kResOk, chunkBody, take + 2, chunkFrame);
            sendFrame(mac, chunkFrame);
            delay(1);
        }
        s_resendCount = 0;
    }
}

// ---------------------------------------------------------------- 接收回调
// Arduino core 2.x：回调签名带 mac 指针；3.x：改成 esp_now_recv_info_t*。
// 回调跑在 WiFi 任务里，只做粗筛与入队，不碰飞控状态。
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    const uint8_t* mac = (info != nullptr) ? info->src_addr : nullptr;
#else
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
#endif
    if (mac == nullptr || data == nullptr || len != (int)kFrameSize) return;
    if (data[kOffType] != kPktRequest) return;  // 'B' 是回执，端点不应该收到
    if (s_rxQueue == nullptr) return;
    RxItem item;
    memcpy(item.mac, mac, sizeof(item.mac));
    memcpy(item.frame, data, kFrameSize);
    xQueueSend(s_rxQueue, &item, 0);
}

}  // namespace

// ---------------------------------------------------------------- 对外接口
bool begin() {
    if (s_started) return true;
    loadPairingState();

    s_rxQueue = xQueueCreate(kRxQueueDepth, sizeof(RxItem));
    if (s_rxQueue == nullptr) {
        Serial.println(F("[espnow] 队列创建失败"));
        return false;
    }

    // 关键：WiFi 停在纯 AP 模式时，ESP-NOW 的接收走不通（IDF 里 ESP-NOW 依附 STA 接口），
    // 表现为 esp_now_init() 成功、但一帧都收不到。切到 AP+STA 两个接口都在，热点照常工作。
    wifi_mode_t mode = WIFI_MODE_NULL;
    esp_wifi_get_mode(&mode);
    if (mode == WIFI_MODE_AP || mode == WIFI_MODE_NULL) {
        esp_wifi_set_mode(WIFI_MODE_APSTA);
        delay(50);
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println(F("[espnow] esp_now_init 失败（WiFi 未启动？）"));
        return false;
    }
    esp_now_register_recv_cb(onEspNowRecv);
    s_started = true;

    Serial.printf("[espnow] 端点就绪：协议 %s  配对 %s  密钥 %s\n", kProtocolId,
                  s_paired ? "已配对" : "未配对（只读命令可用）",
                  strlen(s_key) >= 8 ? "已具备" : "缺失");
    if (s_paired) {
        Serial.printf("[espnow] 已配对的对端：%02X:%02X:%02X:%02X:%02X:%02X\n", s_peerMac[0],
                      s_peerMac[1], s_peerMac[2], s_peerMac[3], s_peerMac[4], s_peerMac[5]);
    }
    return true;
}

void update() {
    if (!s_started) return;

    RxItem item;
    while (xQueueReceive(s_rxQueue, &item, 0) == pdTRUE) {
        processFrame(item.mac, item.frame);
    }

    // 失败保护次数统计（PC 端遥测要显示「本次上电进入失效保护几次」）
    const uint8_t fs = g_last_fs;
    if (fs != FS_NONE && s_lastFs == FS_NONE) {
        if (s_failsafeCount < 0xFFFF) ++s_failsafeCount;
    }
    s_lastFs = fs;

    // 挑战超时作废，避免旧挑战被无限期重放
    if (s_challengeValid && (millis() - s_challengeMs) > kChallengeValidMs) {
        s_challengeValid = false;
    }
}

// 改密钥：只接受 8..32 字节可打印 ASCII（口令），立即写 NVS。
// 两端必须一致，否则签名校验不过、配对永远失败。
bool setPairKey(const char* key, size_t len) {
    if (key == nullptr) return false;
    if (len < 8 || len > kKeyBytes) return false;
    for (size_t i = 0; i < len; ++i) {
        const char c = key[i];
        if (c < 0x21 || c > 0x7E) return false;  // 可打印、无空格
    }
    memcpy(s_key, key, len);
    s_key[len] = '\0';
    rebuildKeyBytes();
    savePairingState();
    return true;
}

void printInfo() {
    uint8_t mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_AP, mac);

    // 密钥指纹：只露 MD5 的前 2 字节。两端 key 一致时指纹才一致，
    // 现场「PC 说配对失败」先比这个，比肉眼比字符串快。
    const el::Digest keyDigest = el::md5(s_keyBytes, kKeyBytes);

    Serial.println();
    Serial.printf("[espnow] 协议 %s   帧长 250 字节（一帧一包，不拆不拼）\n", kProtocolId);

    // 收不到帧时，先看这三行：端点没起来 / 信道对不上，都会表现为「收 0 帧」
    {
        uint8_t primary = 0;
        wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
        const esp_err_t chErr = esp_wifi_get_channel(&primary, &second);
        wifi_mode_t mode = WIFI_MODE_NULL;
        esp_wifi_get_mode(&mode);
        Serial.printf("[espnow] 端点 %s   WiFi 模式 %d   信道 %s\n",
                      s_started ? "已启动" : "未启动（esp_now_init 失败）", (int)mode,
                      chErr == ESP_OK ? String((int)primary).c_str() : "读取失败");
    }
    Serial.printf("[espnow] 本机 MAC %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2],
                  mac[3], mac[4], mac[5]);
    Serial.printf("[espnow] 配对状态：%s\n", s_paired ? "已配对（写参数/解锁放行）"
                                                    : "未配对（只回读类命令）");
    if (s_paired) {
        Serial.printf("[espnow] 对端 MAC %02X:%02X:%02X:%02X:%02X:%02X\n", s_peerMac[0],
                      s_peerMac[1], s_peerMac[2], s_peerMac[3], s_peerMac[4], s_peerMac[5]);
    } else {
        Serial.println("[espnow] 对端 MAC 未记录：请在电脑串口命令行执行 pair start / confirm");
    }
    Serial.printf("[espnow] 密钥指纹 %02X%02X（长度 %u）\n", keyDigest[0], keyDigest[1],
                  (unsigned)strlen(s_key));
    Serial.printf("[espnow] 收 %lu 帧 / 发 %lu 帧 / 坏帧 %lu / 重放 %lu / 拒绝 %lu\n",
                  (unsigned long)s_rxFrames, (unsigned long)s_txFrames, (unsigned long)s_badFrames,
                  (unsigned long)s_replays, (unsigned long)s_denied);
    Serial.printf("[espnow] 回执缓存 %u 条（同请求 ID 只执行一次）\n", (unsigned)kReplyCacheCount);
    Serial.println("[espnow] 收 0 帧的排查顺序：① 上面「端点」是否为已启动 ② 信道是否和 S3 一致"
                   "（S3 默认 1）③ S3 的 PC 口是否插在你打开的那个 USB 上");
}

}  // namespace espnow_link
