#include "telemetry.h"

#include <cstdio>
#include <cstring>

namespace el {

namespace {

// 顺序写入的小工具：所有字段按声明顺序排列，读端必须用同样的顺序。
struct Writer {
    std::vector<uint8_t> buf;
    void u8(uint8_t v) { buf.push_back(v); }
    void u16(uint16_t v) {
        buf.push_back((uint8_t)(v & 0xFF));
        buf.push_back((uint8_t)((v >> 8) & 0xFF));
    }
    void u32(uint32_t v) {
        for (int i = 0; i < 4; ++i) buf.push_back((uint8_t)((v >> (8 * i)) & 0xFF));
    }
    void f32(float f) {
        uint32_t bits = 0;
        std::memcpy(&bits, &f, sizeof(bits));
        u32(bits);
    }
    void i16(int16_t v) { u16((uint16_t)v); }
};

struct Reader {
    const uint8_t* p;
    std::size_t n;
    std::size_t i = 0;
    bool ok = true;
    bool need(std::size_t k) {
        if (!ok || i + k > n) {
            ok = false;
            return false;
        }
        return true;
    }
    uint8_t u8() { return need(1) ? p[i++] : (ok = false, (uint8_t)0); }
    uint16_t u16() {
        if (!need(2)) return 0;
        const uint16_t v = (uint16_t)(p[i] | ((uint16_t)p[i + 1] << 8));
        i += 2;
        return v;
    }
    uint32_t u32() {
        if (!need(4)) return 0;
        uint32_t v = 0;
        for (int k = 0; k < 4; ++k) v |= ((uint32_t)p[i + (std::size_t)k]) << (8 * k);
        i += 4;
        return v;
    }
    float f32() {
        const uint32_t bits = u32();
        float f = 0.0f;
        std::memcpy(&f, &bits, sizeof(f));
        return f;
    }
    int16_t i16() { return (int16_t)u16(); }
    std::size_t remaining() const { return (ok && i <= n) ? (n - i) : 0; }
};

}  // namespace

std::vector<uint8_t> encodeTelemetry(const Telemetry& t) {
    Writer w;
    w.buf.reserve(kTelemetrySize);
    w.u16(t.flags);
    w.u8(t.mode);
    w.u8(t.failsafe);
    w.u8(t.rcSource);
    w.u8(t.filter);
    w.u32(t.uptimeS);
    w.u16(t.loopUs);
    w.f32(t.roll);
    w.f32(t.pitch);
    w.f32(t.yaw);
    w.f32(t.gx);
    w.f32(t.gy);
    w.f32(t.gz);
    w.f32(t.batV);
    w.f32(t.altM);
    w.f32(t.baroAltM);
    w.f32(t.tofM);
    w.f32(t.magHeading);
    w.f32(t.flowVx);
    w.f32(t.flowVy);
    w.u16(t.throttle);
    for (int i = 0; i < 4; ++i) w.u16(t.motor[i]);
    w.u16(t.heapFreeKb);
    w.u16(t.imuAgeMs);
    w.u16(t.failsafeCount);
    // v2：传感器原始量（旧固件不发这一段，PC 端按 available 长度判断）
    w.f32(t.baroPa);
    w.f32(t.baroTempC);
    w.i16(t.magX);
    w.i16(t.magY);
    w.i16(t.magZ);
    w.u8(t.flowQuality);
    return w.buf;
}

bool decodeTelemetry(const uint8_t* data, std::size_t size, Telemetry* out) {
    if (out == nullptr || data == nullptr) return false;
    if (size < kTelemetrySizeV1) return false;   // 至少得是 v1 的 80 字节
    Reader r{data, size};
    Telemetry t;
    t.flags = r.u16();
    t.mode = r.u8();
    t.failsafe = r.u8();
    t.rcSource = r.u8();
    t.filter = r.u8();
    t.uptimeS = r.u32();
    t.loopUs = r.u16();
    t.roll = r.f32();
    t.pitch = r.f32();
    t.yaw = r.f32();
    t.gx = r.f32();
    t.gy = r.f32();
    t.gz = r.f32();
    t.batV = r.f32();
    t.altM = r.f32();
    t.baroAltM = r.f32();
    t.tofM = r.f32();
    t.magHeading = r.f32();
    t.flowVx = r.f32();
    t.flowVy = r.f32();
    t.throttle = r.u16();
    for (int i = 0; i < 4; ++i) t.motor[i] = r.u16();
    t.heapFreeKb = r.u16();
    t.imuAgeMs = r.u16();
    t.failsafeCount = r.u16();
    // v2 追加字段：旧固件没有这一段，缺了就当 0，不判失败
    if (r.remaining() >= 15) {
        t.baroPa = r.f32();
        t.baroTempC = r.f32();
        t.magX = r.i16();
        t.magY = r.i16();
        t.magZ = r.i16();
        t.flowQuality = r.u8();
    }
    if (!r.ok) return false;
    *out = t;
    return true;
}

const char* teleModeName(uint8_t mode) {
    switch (mode) {
        case kModeStabilize: return "自稳";
        case kModeAltHold: return "定高";
        default: return "未知";
    }
}

const char* teleRcSourceName(uint8_t rc) {
    switch (rc) {
        case kRcNone: return "无";
        case kRcExt: return "实体遥控";
        case kRcWeb: return "上位机";
        default: return "未知";
    }
}

const char* teleFilterName(uint8_t filter) {
    switch (filter) {
        case 0: return "互补滤波";
        case 1: return "Mahony";
        case 2: return "Madgwick";
        default: return "未知";
    }
}

const char* teleFailsafeName(uint8_t code) {
    switch (code) {
        case 0: return "正常";
        case 1: return "指令超时";
        case 2: return "上位机断开";
        case 3: return "IMU 故障";
        case 4: return "倾斜超限";
        case 5: return "控制周期异常";
        case 6: return "急停";
        case 7: return "手动上锁";
        case 8: return "电机故障";
        default: return "未知";
    }
}

bool teleHasFlag(const Telemetry& t, uint16_t flag) { return (t.flags & flag) != 0; }

const char* teleSensorTag(bool ok) { return ok ? "在线" : "离线"; }

std::string summarizeTelemetry(const Telemetry& t) {
    char line[512];
    std::snprintf(line, sizeof(line),
                  "姿态 R%+.1f° P%+.1f° Y%+.1f° | 角速度 %.1f/%.1f/%.1f °/s | 电压 %.2fV | 高度 %.2fm(气压 %.2f 激光 %.2f) | "
                  "油门 %u‰ 电机 %u/%u/%u/%u | 模式 %s %s | 遥控 %s | 滤波 %s | 堆 %uKB | IMU %ums | 运行 %us",
                  (double)t.roll, (double)t.pitch, (double)t.yaw, (double)t.gx, (double)t.gy, (double)t.gz,
                  (double)t.batV, (double)t.altM, (double)t.baroAltM, (double)t.tofM, (unsigned)t.throttle,
                  (unsigned)t.motor[0], (unsigned)t.motor[1], (unsigned)t.motor[2], (unsigned)t.motor[3],
                  teleModeName(t.mode), teleHasFlag(t, kTeleArmed) ? "已解锁" : "已上锁", teleRcSourceName(t.rcSource),
                  teleFilterName(t.filter), (unsigned)t.heapFreeKb, (unsigned)t.imuAgeMs, (unsigned)t.uptimeS);
    return std::string(line);
}

std::string telemetryCsvHeader() {
    return "roll,pitch,yaw,gx,gy,gz,batV,altM,baroM,tofM,magHeading,flowVx,flowVy,throttle,"
           "m0,m1,m2,m3,flags,failsafe,loopUs,uptimeS,heapKB,imuAgeMs,"
           "baroPa,baroTempC,magX,magY,magZ,flowQuality";
}

std::string telemetryCsvLine(const Telemetry& t) {
    char line[512];
    std::snprintf(line, sizeof(line),
                  "%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%.3f,%.3f,%u,%u,%u,%u,%u,"
                  "0x%04X,%u,%u,%u,%u,%u,%.1f,%.2f,%d,%d,%d,%u",
                  (double)t.roll, (double)t.pitch, (double)t.yaw, (double)t.gx, (double)t.gy,
                  (double)t.gz, (double)t.batV, (double)t.altM, (double)t.baroAltM, (double)t.tofM,
                  (double)t.magHeading, (double)t.flowVx, (double)t.flowVy, (unsigned)t.throttle,
                  (unsigned)t.motor[0], (unsigned)t.motor[1], (unsigned)t.motor[2],
                  (unsigned)t.motor[3], (unsigned)t.flags, (unsigned)t.failsafe,
                  (unsigned)t.loopUs, (unsigned)t.uptimeS, (unsigned)t.heapFreeKb,
                  (unsigned)t.imuAgeMs, (double)t.baroPa, (double)t.baroTempC,
                  (int)t.magX, (int)t.magY, (int)t.magZ, (unsigned)t.flowQuality);
    return std::string(line);
}

}  // namespace el
