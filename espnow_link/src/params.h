// 参数表：PC 与无人机共用的一套「变量字典」
//
// 设计要点（对应 2026-11-28 与用户的约定）：
//   * 链路上一律传「变量」，不传命令行文本；中文标签/单位/取值范围全部由 PC 本地补。
//   * 每个参数有稳定的 16 位 ID，固件升级只要 ID 不变，PC 端无需跟着改。
//   * 值统一按 float 传（u8/u32 在两端做转换），一帧能塞 33 组 (id + float)。
//
// ID 分段：
//   0x01xx 飞行配置（RuntimeConfig）
//   0x02xx PID（Tunings）
//   0x03xx 定高（alt_hold.ino 的 g_ah_*）
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace el {

enum ParamId : uint16_t {
    kParamMaxAngleDeg = 0x0101,   // 最大倾斜角
    kParamMaxYawRateDps = 0x0102, // 最大偏航角速度
    kParamTiltDisarmDeg = 0x0103, // 倾斜保护上锁角
    kParamCmdTimeoutMs = 0x0104,  // 指令超时
    kParamTelemPeriodMs = 0x0105, // 遥测周期
    kParamTorqueScaleMin = 0x0106,
    kParamTorqueScaleSlope = 0x0107,
    kParamRcPriority = 0x0108,    // 0=实体遥控优先 1=网页遥控优先
    kParamDebugMode = 0x0109,     // 1=调试模式（跳过解锁检查）

    kParamAngleKp = 0x0201,
    kParamAngleKi = 0x0202,
    kParamAngleKd = 0x0203,
    kParamRateKp = 0x0211,
    kParamRateKi = 0x0212,
    kParamRateKd = 0x0213,
    kParamYawKp = 0x0221,
    kParamYawKi = 0x0222,
    kParamYawKd = 0x0223,

    kParamAhKp = 0x0301,
    kParamAhKi = 0x0302,
    kParamAhKd = 0x0303,
    kParamAhMaxCorr = 0x0304,
};

struct ParamInfo {
    uint16_t id;
    const char* name;   // 协议里的 ASCII 名（小写下划线）
    const char* label;  // 界面用的中文名
    const char* unit;   // 单位，没有就空串
    float minValue;     // 允许写入的下限（含）
    float maxValue;     // 允许写入的上限（含）
    float defaultValue; // 出厂默认值（sim 用它初始化）
    int decimals;       // 显示小数位
};

// 表本身
const ParamInfo* paramTable();
std::size_t paramCount();

// 查找：找不到返回 nullptr
const ParamInfo* findParamById(uint16_t id);
const ParamInfo* findParamByName(const std::string& name);  // 支持 "angle_kp" / "ANGLE_KP"

// 一帧最多能带的参数条目数（每条约 6 字节，留一点余量）
constexpr std::size_t kMaxParamsPerFrame = 30;

// 把值按参数的小数位格式化成人类可读文本（带单位）
std::string formatParamValue(const ParamInfo& info, float value);

// 只要数字、不带单位（表格分列显示 / 编辑框回填用）
std::string formatParamNumber(const ParamInfo& info, float value);

// 值是否在允许范围内
bool paramValueInRange(const ParamInfo& info, float value);

}  // namespace el
