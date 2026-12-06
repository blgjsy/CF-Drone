// 结构化遥测快照：一次请求拿回「变量」，而不是让无人机返回一整屏中文文本。
//
// 约定（与用户 2026-11-28 的答复一致）：链路只传数值与标志位，单位/中文标签/
// 小数位全部由 PC 端本地补，固件不用为排版负责，包也永远不会超过 200 字节。
//
// 字节序：请求/回执头用大端（沿用 v1），遥测体统一小端（浮点两端都是本机格式，
// 省一次翻转，也方便固件直接 memcpy 字段）。解码只认自己的编码，不跨平台交换。
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace el {

// 状态位（flags）
enum TelemetryFlag : uint16_t {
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
    kTeleFailsafe = 0x0400,   // 当前处于失效保护
    kTeleLowBattery = 0x0800,  // 电压低于告警阈值
};

// 控制模式
enum TeleMode : uint8_t {
    kModeStabilize = 0,  // 自稳（角度环）
    kModeAltHold = 1,    // 定高
};

// 遥控来源
enum TeleRcSource : uint8_t {
    kRcNone = 0,
    kRcExt = 1,   // 实体遥控（SBUS/CRSF）
    kRcWeb = 2,   // 上位机/网页摇杆
};

struct Telemetry {
    uint16_t flags = 0;
    uint8_t mode = kModeStabilize;
    uint8_t failsafe = 0;   // FS_* 故障码
    uint8_t rcSource = kRcNone;
    uint8_t filter = 0;     // 滤波器类型（0 互补 1 Mahony 2 Madgwick）

    uint32_t uptimeS = 0;   // 上电秒数
    uint16_t loopUs = 0;    // 控制周期（微秒）

    float roll = 0.0f;      // 姿态角（度）
    float pitch = 0.0f;
    float yaw = 0.0f;

    float gx = 0.0f;        // 机体角速度（度/秒）
    float gy = 0.0f;
    float gz = 0.0f;

    float batV = 0.0f;      // 电池电压（伏）
    float altM = 0.0f;      // 融合高度（米）
    float baroAltM = 0.0f;  // 气压高度（米）
    float tofM = 0.0f;      // 激光测距（米）
    float magHeading = 0.0f;  // 磁航向（度）
    float flowVx = 0.0f;      // 光流速度（米/秒）
    float flowVy = 0.0f;

    uint16_t throttle = 0;  // 当前油门 0..1000
    uint16_t motor[4] = {0, 0, 0, 0};  // 四路输出 0..1000

    uint16_t heapFreeKb = 0;  // 剩余堆（KB）
    uint16_t imuAgeMs = 0;    // IMU 最近样本距今（毫秒）
    uint16_t failsafeCount = 0;  // 本次上电累计进入失效保护次数

    // ---- v2 追加：把「所有传感器」的原始量都带出来（旧固件只发 80 字节，解码时按长度判断）----
    float baroPa = 0.0f;      // 气压（帕）
    float baroTempC = 0.0f;   // 气压计温度（摄氏度）
    int16_t magX = 0;         // 磁力计三轴原始值
    int16_t magY = 0;
    int16_t magZ = 0;
    uint8_t flowQuality = 0;  // 光流质量 0..255
};

// 固定长度编码（小端）
constexpr std::size_t kTelemetrySize = 95;   // v2；v1 是 80 字节，decode 仍兼容
constexpr std::size_t kTelemetrySizeV1 = 80;
static_assert(kTelemetrySize <= 200, "遥测快照必须能塞进一个包的内容区");

std::vector<uint8_t> encodeTelemetry(const Telemetry& tele);
bool decodeTelemetry(const uint8_t* data, std::size_t size, Telemetry* out);

// 本地化文本（PC 端排版，固件不参与）
const char* teleModeName(uint8_t mode);
const char* teleRcSourceName(uint8_t rc);
const char* teleFilterName(uint8_t filter);
const char* teleFailsafeName(uint8_t code);
bool teleHasFlag(const Telemetry& tele, uint16_t flag);

// 传感器在线位（直接复用 flags 里的 baro/mag/tof/flow/extRc 位）
const char* teleSensorTag(bool ok);

// 一行摘要，命令行 `telem` 用
std::string summarizeTelemetry(const Telemetry& tele);

// 遥测 CSV（列顺序固定，Excel 直接导入；time 列由 Logger 补在最前面）
std::string telemetryCsvHeader();
std::string telemetryCsvLine(const Telemetry& tele);

}  // namespace el
