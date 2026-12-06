#include "params.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace el {

namespace {

// 默认值/范围都对齐 ESP32-Drone 的 config.h 与 storage.ino（2026-11-28 抓取）：
//   角度环 2.0/0.001/0、角速率 0.010/0/0.00008、偏航 0.030/0.005/0
//   定高 0.60/0.10/0.25/0.35；最大倾斜 30°、偏航 180°/s、倾斜上锁 80°、
//   指令超时 300ms、遥测 50ms、扭矩缩放 0.20 + 斜率 2.0
const ParamInfo kParams[] = {
    {kParamMaxAngleDeg, "max_angle_deg", "最大倾斜角", "°", 5.0f, 80.0f, 30.0f, 1},
    {kParamMaxYawRateDps, "max_yaw_rate_dps", "最大偏航角速度", "°/s", 10.0f, 720.0f, 180.0f, 0},
    {kParamTiltDisarmDeg, "tilt_disarm_deg", "倾斜保护上锁角", "°", 30.0f, 120.0f, 80.0f, 0},
    {kParamCmdTimeoutMs, "cmd_timeout_ms", "指令超时", "ms", 50.0f, 2000.0f, 300.0f, 0},
    {kParamTelemPeriodMs, "telem_period_ms", "遥测周期", "ms", 10.0f, 1000.0f, 50.0f, 0},
    {kParamTorqueScaleMin, "torque_scale_min", "低油门扭矩下限", "", 0.0f, 1.0f, 0.20f, 2},
    {kParamTorqueScaleSlope, "torque_scale_slope", "扭矩缩放斜率", "", 0.0f, 10.0f, 2.0f, 2},
    {kParamRcPriority, "rc_priority", "遥控优先(0实体/1网页)", "", 0.0f, 1.0f, 0.0f, 0},
    {kParamDebugMode, "debug_mode", "调试模式(1跳过检查)", "", 0.0f, 1.0f, 0.0f, 0},

    {kParamAngleKp, "angle_kp", "角度环 P", "", 0.0f, 50.0f, 2.0f, 4},
    {kParamAngleKi, "angle_ki", "角度环 I", "", 0.0f, 10.0f, 0.001f, 5},
    {kParamAngleKd, "angle_kd", "角度环 D", "", 0.0f, 10.0f, 0.0f, 5},
    {kParamRateKp, "rate_kp", "角速率 P", "", 0.0f, 5.0f, 0.010f, 5},
    {kParamRateKi, "rate_ki", "角速率 I", "", 0.0f, 5.0f, 0.0f, 6},
    {kParamRateKd, "rate_kd", "角速率 D", "", 0.0f, 0.01f, 0.00008f, 6},
    {kParamYawKp, "yaw_kp", "偏航 P", "", 0.0f, 5.0f, 0.030f, 4},
    {kParamYawKi, "yaw_ki", "偏航 I", "", 0.0f, 5.0f, 0.005f, 5},
    {kParamYawKd, "yaw_kd", "偏航 D", "", 0.0f, 5.0f, 0.0f, 5},

    {kParamAhKp, "ah_kp", "定高 P", "", 0.0f, 5.0f, 0.60f, 3},
    {kParamAhKi, "ah_ki", "定高 I", "", 0.0f, 5.0f, 0.10f, 3},
    {kParamAhKd, "ah_kd", "定高 D", "", 0.0f, 5.0f, 0.25f, 3},
    {kParamAhMaxCorr, "ah_max_corr", "定高修正限幅", "", 0.0f, 1.0f, 0.35f, 3},
};

constexpr std::size_t kParamCount = sizeof(kParams) / sizeof(kParams[0]);

}  // namespace

const ParamInfo* paramTable() { return kParams; }

std::size_t paramCount() { return kParamCount; }

const ParamInfo* findParamById(uint16_t id) {
    for (std::size_t i = 0; i < kParamCount; ++i) {
        if (kParams[i].id == id) return &kParams[i];
    }
    return nullptr;
}

const ParamInfo* findParamByName(const std::string& name) {
    if (name.empty()) return nullptr;
    // 允许 "angle_kp" / "ANGLE_KP" / "0x0201" 三种写法
    if (name.size() > 2 && (name[0] == '0') && (name[1] == 'x' || name[1] == 'X')) {
        const unsigned long id = std::strtoul(name.c_str() + 2, nullptr, 16);
        return findParamById((uint16_t)id);
    }
    for (std::size_t i = 0; i < kParamCount; ++i) {
        const char* a = kParams[i].name;
        const char* b = name.c_str();
        std::size_t k = 0;
        while (a[k] != '\0' && b[k] != '\0' && std::tolower((unsigned char)a[k]) == std::tolower((unsigned char)b[k])) {
            ++k;
        }
        if (a[k] == '\0' && b[k] == '\0') return &kParams[i];
    }
    return nullptr;
}

std::string formatParamValue(const ParamInfo& info, float value) {
    char buf[64];
    // 小数位越多，界面上越容易看出 PID 的细调；整数参数就不显示 .0
    if (info.decimals <= 0) {
        std::snprintf(buf, sizeof(buf), "%.0f", (double)value);
    } else {
        std::snprintf(buf, sizeof(buf), "%.*f", info.decimals, (double)value);
    }
    std::string text(buf);
    if (info.unit != nullptr && info.unit[0] != '\0') {
        text += ' ';
        text += info.unit;
    }
    return text;
}

std::string formatParamNumber(const ParamInfo& info, float value) {
    char buf[64];
    if (info.decimals <= 0) {
        std::snprintf(buf, sizeof(buf), "%.0f", (double)value);
    } else {
        std::snprintf(buf, sizeof(buf), "%.*f", info.decimals, (double)value);
    }
    return std::string(buf);
}

bool paramValueInRange(const ParamInfo& info, float value) {
    if (!(value == value)) return false;  // NaN
    return value >= info.minValue && value <= info.maxValue;
}

}  // namespace el
