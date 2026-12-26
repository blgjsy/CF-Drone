/**
 * @file sensors.ino
 * @brief 新板扩展传感器驱动：MS5611 气压计、QMC5883L 磁罗盘、VL53L1X 激光测距、PMW3901 光流
 *
 * 设计原则（与耀坤飞控原有风格一致）：
 *   1. 全部 **非阻塞**：MS5611 用状态机（每次只发命令/读结果，绝不 delay 等转换），
 *      其余传感器按 20~50 Hz 限频轮询，单次 I2C/SPI 传输 <1 ms，不会拖慢 500 Hz 控制循环。
 *   2. **可降级**：每个传感器独立开关（config.h 第三部分），探测失败只会把对应功能
 *      标记为不可用，不影响 IMU/控制/网页等核心功能。
 *   3. **引脚集中**：所有引脚都在 config.h 第三部分定义，新 PCB 确定后只改那一处。
 *
 * @brief 淘宝店: 耀坤智联 https://shop35432590.taobao.com/
 * @brief 哔哩哔哩B站：耀坤智联 ；
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 */

#include "drone_types.h"
#include "config.h"
#include <Wire.h>
#include <SPI.h>
#include <math.h>

// 新传感器所用的 I2C 总线：
//   kSensorI2cBus=1 → Wire1（独立总线）；0 → Wire（与 IMU 共用）
//   kTofI2cBus    → 激光测距可以单独挂另一条总线（火龙果 2.0 就是这样：
//                   气压计/磁罗盘在 I2C1，激光在 I2C2），其余板型两者相同即可。
#if kSensorI2cBus
#define SENSOR_I2C Wire1
#else
#define SENSOR_I2C Wire
#endif
#if kTofI2cBus
#define TOF_I2C Wire1
#else
#define TOF_I2C Wire
#endif

// 可选第三方库：VL53L1X 激光测距依赖 Pololu 的 VL53L1X 库（库管理器可装 1.3.1）。
// 注意：这里**不能用 `#if __has_include(<VL53L1X.h>)`** 包起来 —— Arduino 的库依赖
// 扫描只识别「平铺的 #include」，藏在 `__has_include` 条件里的 include 不会被解析成
// 依赖，库目录不会进编译路径，于是 `__has_include` 恒为假、驱动被整体编译掉，
// 表现为「激光/光流永远不可用」，而且编译产物大小、日志都看不出任何异常。
// 所以改成由 kEnableTof 这个普通宏控制：装了库就保持 1；没装库的机器把它改 0。
#if kEnableTof
  #include <VL53L1X.h>
  #define HAVE_VL53L1X_LIB 1
#endif

#if kEnableFlow
  // 光流自带驱动（见下方 PMW3901 段），不需要第三方库
#endif

SensorState g_sensors = {};
volatile bool g_baro_cal_request = false;

// ============================================================================
// MS5611 气压计（I2C）
//   非阻塞状态机：空闲 → 发 D1 → 等 10ms 读 D1、发 D2 → 等 10ms 读 D2、算高度
//   每轮约 20ms（50 Hz），足够定高使用。
// ============================================================================
#if kEnableBaro

static uint8_t  s_baro_addr = kBaroAddr;
static uint16_t s_baro_c[7] = {0};       // PROM 校准系数 C1~C6
static float    s_baro_p0_pa = 0.0f;     // 基准压力（Pa）
static float    s_baro_alt_lpf = 0.0f;   // 低通后的相对高度
static bool     s_baro_lpf_init = false;
static uint32_t s_baro_d1 = 0, s_baro_d2 = 0;
static uint8_t  s_baro_stage = 0;        // 0=空闲, 1=等D1, 2=等D2
static uint32_t s_baro_t0 = 0;
static uint8_t  s_baro_base_count = 0;   // 基准采样计数
static float    s_baro_base_sum = 0.0f;

static bool baroWriteCmd(uint8_t cmd) {
  SENSOR_I2C.beginTransmission(s_baro_addr);
  SENSOR_I2C.write(cmd);
  return SENSOR_I2C.endTransmission() == 0;
}

static bool baroReadBytes(uint8_t *buf, uint8_t len) {
  if (SENSOR_I2C.requestFrom((int)s_baro_addr, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = SENSOR_I2C.read();
  return true;
}

static bool baroReadProm() {
  for (uint8_t i = 0; i < 7; i++) {
    if (!baroWriteCmd((uint8_t)(0xA0 | (i << 1)))) return false;
    delayMicroseconds(300);            // PROM 读取需要短暂间隔
    uint8_t b[2];
    if (!baroReadBytes(b, 2)) return false;
    s_baro_c[i] = ((uint16_t)b[0] << 8) | b[1];
  }
  // C1/C2/C5/C6 为 0 说明不是 MS5611 或读取失败
  return (s_baro_c[1] != 0 && s_baro_c[2] != 0 && s_baro_c[5] != 0 && s_baro_c[6] != 0);
}

static bool baroBegin() {
  const uint8_t addrs[2] = {kBaroAddr, kBaroAddrAlt};
  for (uint8_t k = 0; k < 2; k++) {
    s_baro_addr = addrs[k];
    if (!baroWriteCmd(0x1E)) continue;  // 软复位
    delay(4);
    if (!baroReadProm()) continue;
    s_baro_p0_pa = 0.0f;
    s_baro_base_count = 0;
    s_baro_base_sum = 0.0f;
    s_baro_stage = 0;
    return true;
  }
  return false;
}

// 由压力计算高度（国际标准大气）
static float baroAltitudeFromPa(float pa, float p0) {
  if (!(pa > 0) || !(p0 > 0)) return NAN;
  return 44330.8f * (1.0f - powf(pa / p0, 0.190284f));
}

static void baroCompute() {
  const float C1 = (float)s_baro_c[1], C2 = (float)s_baro_c[2], C3 = (float)s_baro_c[3];
  const float C4 = (float)s_baro_c[4], C5 = (float)s_baro_c[5], C6 = (float)s_baro_c[6];

  const int32_t dT = (int32_t)s_baro_d2 - (int32_t)(C5 * 256.0f);
  const int32_t TEMP = 2000 + (int32_t)(((int64_t)dT * (int64_t)C6) / 8388608);
  const int64_t OFF = ((int64_t)C2 << 16) + ((int64_t)C4 * dT) / 128;
  const int64_t SENS = ((int64_t)C1 << 15) + ((int64_t)C3 * dT) / 256;
  const int32_t P = (int32_t)(((((int64_t)s_baro_d1 * SENS) >> 21) - OFF) >> 15);
  if (P <= 0) return;

  g_sensors.baro_pressure_pa = (float)P;   // 原始压力（CLI 的 baro 命令）
  g_sensors.baro_temp_c = TEMP / 100.0f;

  // 前 8 个样本平均作为基准压力（等于把开机位置标定为 0 米）
  if (!(s_baro_p0_pa > 0)) {
    s_baro_base_sum += (float)P;
    s_baro_base_count++;
    if (s_baro_base_count >= 8) s_baro_p0_pa = s_baro_base_sum / (float)s_baro_base_count;
    return;
  }

  const float alt = baroAltitudeFromPa((float)P, s_baro_p0_pa);
  if (!isFinitef(alt)) return;

  if (!s_baro_lpf_init) {
    s_baro_alt_lpf = alt;
    s_baro_lpf_init = true;
  } else {
    // 50 Hz 采样，alpha=0.15 约 0.2 s 时间常数，兼顾平滑与响应
    s_baro_alt_lpf += 0.15f * (alt - s_baro_alt_lpf);
  }
  g_sensors.baro_alt_m = s_baro_alt_lpf;
  g_sensors.baro_ok = true;
  g_sensors.alt_update_ms = millis();
}

// 非阻塞推进 MS5611 转换状态机
static void baroPoll() {
  const uint32_t now = millis();
  if (s_baro_stage == 0) {
    baroWriteCmd(0x48);                // D1，OSR=4096（约 9 ms）
    s_baro_t0 = now;
    s_baro_stage = 1;
  } else if (s_baro_stage == 1 && (now - s_baro_t0) >= 10) {
    uint8_t b[3];
    if (baroReadBytes(b, 3)) s_baro_d1 = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    baroWriteCmd(0x58);                // D2，OSR=4096
    s_baro_t0 = now;
    s_baro_stage = 2;
  } else if (s_baro_stage == 2 && (now - s_baro_t0) >= 10) {
    uint8_t b[3];
    if (baroReadBytes(b, 3)) {
      s_baro_d2 = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
      baroCompute();
    }
    s_baro_stage = 0;
  }
}

#endif // kEnableBaro

// ============================================================================
// QMC5883L 磁罗盘（I2C，地址 0x0D）
//   用 IMU 的姿态做倾斜补偿，输出 0~360° 磁航向。
//   硬磁偏置 kMagOffX/Y/Z 可在 config.h 调整（后续用校准流程自动求）。
// ============================================================================
#if kEnableMag

static const float kMagOffX = 0.0f;
static const float kMagOffY = 0.0f;
static const float kMagOffZ = 0.0f;

static bool magWriteReg(uint8_t reg, uint8_t val) {
  SENSOR_I2C.beginTransmission(kMagAddr);
  SENSOR_I2C.write(reg);
  SENSOR_I2C.write(val);
  return SENSOR_I2C.endTransmission() == 0;
}

static bool magReadRaw(int16_t *mx, int16_t *my, int16_t *mz, uint8_t *status) {
  SENSOR_I2C.beginTransmission(kMagAddr);
  SENSOR_I2C.write((uint8_t)0x00);
  if (SENSOR_I2C.endTransmission(false) != 0) return false;
  if (SENSOR_I2C.requestFrom((int)kMagAddr, 7) != 7) return false;
  uint8_t b[7];
  for (uint8_t i = 0; i < 7; i++) b[i] = SENSOR_I2C.read();
  *mx = (int16_t)((b[1] << 8) | b[0]);
  *my = (int16_t)((b[3] << 8) | b[2]);
  *mz = (int16_t)((b[5] << 8) | b[4]);
  if (status) *status = b[6];
  return true;
}

static bool magBegin() {
  magWriteReg(0x0A, 0x80);   // 软复位
  delay(10);
  magWriteReg(0x0B, 0x01);   // SET/RESET 周期
  magWriteReg(0x09, 0x1D);   // 连续模式 / 200Hz / 8G / 512 OSR
  magWriteReg(0x0A, 0x00);   // 正常模式
  delay(5);
  int16_t x, y, z;
  uint8_t st = 0;
  return magReadRaw(&x, &y, &z, &st);
}

static void magPoll() {
  int16_t mx, my, mz;
  uint8_t st = 0;
  if (!magReadRaw(&mx, &my, &mz, &st)) return;
  if (st & 0x01) return;                 // 数据未就绪
  if (mx == 0 && my == 0 && mz == 0) return;

  const float fx = (float)mx - kMagOffX;
  const float fy = (float)my - kMagOffY;
  const float fz = (float)mz - kMagOffZ;

  g_sensors.mag_x = mx;   // 原始值（CLI 的 mag 命令）
  g_sensors.mag_y = my;
  g_sensors.mag_z = mz;

  // 倾斜补偿（用 IMU 当前横滚/俯仰）
  const float r = g_roll_deg * DEG_TO_RAD;
  const float p = g_pitch_deg * DEG_TO_RAD;
  const float xh = fx * cosf(p) + fz * sinf(p);
  const float yh = fx * sinf(r) * sinf(p) + fy * cosf(r) - fz * sinf(r) * cosf(p);
  float hdg = atan2f(-yh, xh) * RAD_TO_DEG;
  if (hdg < 0.0f) hdg += 360.0f;

  g_sensors.mag_heading_deg = hdg;
  g_sensors.mag_ok = true;
}

#endif // kEnableMag

// ============================================================================
// VL53L1X 激光测距（I2C，地址 0x29）
//   完整初始化序列较长，这里适配 Pololu 的 VL53L1X 库（Arduino 库管理器可装）。
//   未安装库时 tof_ok=false，定高自动退化为只用气压计。
// ============================================================================
#if kEnableTof && defined(HAVE_VL53L1X_LIB)
static VL53L1X s_tof;
#endif

static bool tofBegin() {
#if kEnableTof && defined(HAVE_VL53L1X_LIB)
  s_tof.setBus(&TOF_I2C);   // 激光可能单独挂一条总线（见 kTofI2cBus）
  s_tof.setTimeout(500);
  if (!s_tof.init()) return false;
  s_tof.setDistanceMode(VL53L1X::Short);
  s_tof.setMeasurementTimingBudget(20000);
  s_tof.startContinuous(50);
  return true;
#else
  return false;
#endif
}

static void tofPoll() {
#if kEnableTof && defined(HAVE_VL53L1X_LIB)
  if (!s_tof.dataReady()) return;
  if (!s_tof.read()) return;
  const float d = s_tof.ranging_data.range_mm / 1000.0f;
  if (d > 0.01f && d < 8.0f) {
    g_sensors.tof_m = d;
    g_sensors.tof_ok = true;
    g_sensors.alt_update_ms = millis();
  } else if (d >= 8.0f) {
    g_sensors.tof_ok = false;          // 超出量程，视为不可用
  }
#endif
}

// ============================================================================
// VL53L1X 体检：把「到底挂在哪条总线/哪组引脚上」一次问清楚
//   背景：VL53L1X 固定地址 0x29，插错座、没共地、没供电、XSHUT 被拉低，
//   表现都是"初始化失败"，光看日志分不清是软件还是接线。这里把 4 种
//   总线+引脚组合各扫一遍 I2C，并对命中的 0x29 直接试初始化+测距。
// ============================================================================
void tofProbe() {
  Serial.println(F("──────── 激光测距体检（总线 × 引脚 组合扫描）────────"));
#if kEnableTof && defined(HAVE_VL53L1X_LIB)
  struct Combo {
    uint8_t bus;
    int8_t sda;
    int8_t scl;
    const char *label;
  };
  static const Combo combos[] = {
      {1, kTofI2cSda, kTofI2cScl, "I2C1 + 配置引脚（激光座默认）"},
      {0, kSensorI2cSda, kSensorI2cScl, "I2C0 + 传感器引脚（21/22）"},
      {1, kSensorI2cSda, kSensorI2cScl, "I2C1 + 21/22"},
      {0, kTofI2cSda, kTofI2cScl, "I2C0 + 激光座引脚"},
  };
  bool found_029 = false;

  for (uint8_t i = 0; i < sizeof(combos) / sizeof(combos[0]); i++) {
    const Combo &c = combos[i];
#if defined(SOC_I2C_NUM) && (SOC_I2C_NUM >= 2)
    TwoWire *bus = c.bus ? &Wire1 : &Wire;
#else
    TwoWire *bus = &Wire;
#endif
    bus->begin(c.sda, c.scl, 100000);
    delay(3);

    char list[128];
    list[0] = '\0';
    uint8_t n = 0;
    bool has_029 = false;
    for (uint8_t a = 0x08; a < 0x78; a++) {
      bus->beginTransmission(a);
      if (bus->endTransmission() == 0) {
        n++;
        if (a == 0x29) has_029 = true;
        char tmp[10];
        snprintf(tmp, sizeof(tmp), " 0x%02X", a);
        if (strlen(list) + strlen(tmp) < sizeof(list) - 1) strcat(list, tmp);
      }
    }
    Serial.printf("  %-30s SDA=%2d SCL=%2d → %u 个设备%s\n", c.label, c.sda, c.scl, n,
                  n ? list : "（无应答）");

    // 命中 0x29 就当场试一次初始化 + 测距
    if (has_029) {
      found_029 = true;
      s_tof.setBus(bus);
      s_tof.setTimeout(400);
      if (s_tof.init()) {
        s_tof.setDistanceMode(VL53L1X::Short);
        s_tof.setMeasurementTimingBudget(20000);
        s_tof.startContinuous(50);
        delay(150);
        if (s_tof.read()) {
          Serial.printf("    ✅ 0x29 初始化成功，测得 %.0f mm（范围状态 %u）\n",
                        (double)s_tof.ranging_data.range_mm,
                        (unsigned)s_tof.ranging_data.range_status);
          g_sensors.tof_ok = true;
          g_sensors.tof_m = s_tof.ranging_data.range_mm / 1000.0f;
        } else {
          Serial.println(F("    ⚠ 0x29 初始化成功但读不到数据（模块可能未完全上电/XSHUT 未释放）"));
        }
      } else {
        Serial.println(F("    ⚠ 0x29 有应答但初始化失败（供电不足或 XSHUT 被拉低最常见）"));
      }
    }
  }

  if (!found_029) {
    Serial.println(F("  结论：任何组合都没有 0x29 应答 → 模块没插好 / 没供电 / SDA·SCL 接反 / XSHUT 悬空"));
  }
  // 恢复配置里的总线与引脚，避免体检把运行时状态改乱
#if kTofI2cBus != kSensorI2cBus
  TOF_I2C.begin(kTofI2cSda, kTofI2cScl, kSensorI2cHz);
#else
  SENSOR_I2C.begin(kSensorI2cSda, kSensorI2cScl, kSensorI2cHz);
#endif
  g_sensors.tof_ok = tofBegin();
  Serial.printf("  已按配置恢复：%s\n", g_sensors.tof_ok ? "激光可用" : "激光仍不可用");
#else
  Serial.println(F("  当前固件未启用激光（kEnableTof=0 或未安装 VL53L1X 库）"));
#endif
}

// ============================================================================
// PMW3901 光流（SPI，独立总线）
//   为什么不用现成的 Bitcraze_PMW3901 库：那个库内部**硬编码全局 SPI 对象**，
//   而火龙果 2.0 的 IMU 已经占住全局 SPI（经典 ESP32 上是 VSPI = SPI3_HOST，
//   SCK18/MISO19/MOSI23/CS5），
//   光流又固定接在另外 4 个脚上（CLK14/MISO12/MOSI13/CS15）。同一个 SPI 对象
//   没法同时服务两组脚——改脚位就会把 IMU 打死（姿态全 0、控制循环停摆）。
//   这里自带一个只用 60 行的驱动，并挂在另一条硬件总线上（HSPI / SPI2_HOST），
//   两条总线各走各的，IMU 与光流可以同时在线。
//   寄存器初始化序列参考 Bitcraze_PMW3901（MIT），附加读数带 suqality(0x07)。
// ============================================================================
#if kEnableFlow
// 光流用哪条 SPI 硬件总线：必须避开全局 SPI 实例占用的那条。
// 以 arduino-esp32 3.3.12 的 libraries/SPI/src/SPI.cpp:354-358 为准：
//   ESP32 经典款：SPIClass SPI(VSPI)  → SPI3_HOST，IMU 用的正是它（18/19/23/5）
//   ESP32-S3 等 ：SPIClass SPI(FSPI)  → SPI2_HOST
// 所以光流要选另一条总线：经典 ESP32 用 HSPI(2)，S3 用 HSPI(1)=SPI3_HOST。
// 经典 ESP32 的 HSPI 默认脚位恰好就是光流插座（14/12/13/15）。
//
// ⚠ 2026-11-28 的版本这里写成了「VSPI」，和 IMU 的全局 SPI 是**同一条 SPI3**：
//   s_flow_spi.begin(14,12,13,15) 会把 SPI3 的 MISO 输入从 GPIO19 改接到 GPIO12，
//   光流探测失败调用的 s_flow_spi.end() 又把它 detach 成常量 0、并 spiStopBus()
//   清零 SPI3 寄存器 → 之后 IMU 永远读 0x00。这就是「IMU 跑一会儿就掉线」的根因
//   （复核见 复核报告_IMU掉线与堆崩溃_20261226.md，第 2 节）。
#if defined(HSPI)
  #define kFlowSpiBus HSPI          // 经典 ESP32：2(SPI2_HOST)；S3：1(SPI3_HOST)
#elif defined(FSPI)
  #define kFlowSpiBus FSPI          // 仅在没有 HSPI 的型号上兜底
#else
  #define kFlowSpiBus 1             // 兜底：SPI2_HOST
#endif

// 编译期防呆：经典 ESP32 上全局 SPI 就是 VSPI，光流若再选 VSPI 会打死 IMU
#if CONFIG_IDF_TARGET_ESP32 && (kFlowSpiBus == VSPI)
  #error "kFlowSpiBus 不能是 VSPI：Arduino-ESP32 的全局 SPI 就是 VSPI（IMU 在用），光流要用 HSPI"
#endif
static SPIClass s_flow_spi(kFlowSpiBus);       // 与 IMU 的全局 SPI 互不干扰
static uint32_t s_flow_last_ms = 0;
static const float kFlowRadPerCount = 0.0035f; // rad / count（需按镜头标定）
static bool s_flow_bus_ready = false;

static inline void flowSelect() { digitalWrite(kFlowCsPin, LOW); delayMicroseconds(50); }
static inline void flowDeselect() { delayMicroseconds(50); digitalWrite(kFlowCsPin, HIGH); }

static void flowRegWrite(uint8_t reg, uint8_t value) {
  s_flow_spi.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
  flowSelect();
  s_flow_spi.transfer(reg | 0x80);
  s_flow_spi.transfer(value);
  flowDeselect();
  s_flow_spi.endTransaction();
  delayMicroseconds(120);
}

static uint8_t flowRegRead(uint8_t reg) {
  s_flow_spi.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
  flowSelect();
  s_flow_spi.transfer(reg & 0x7F);
  delayMicroseconds(50);
  const uint8_t v = s_flow_spi.transfer(0x00);
  flowDeselect();
  s_flow_spi.endTransaction();
  delayMicroseconds(20);
  return v;
}

/** PMW3901 性能优化寄存器（原厂 / Bitcraze 推荐值，缺一不可） */
static void flowInitRegisters() {
  flowRegWrite(0x7F, 0x00); flowRegWrite(0x61, 0xAD);
  flowRegWrite(0x7F, 0x03); flowRegWrite(0x40, 0x00);
  flowRegWrite(0x7F, 0x05); flowRegWrite(0x41, 0xB3);
  flowRegWrite(0x43, 0xF1); flowRegWrite(0x45, 0x14);
  flowRegWrite(0x5B, 0x32); flowRegWrite(0x5F, 0x34);
  flowRegWrite(0x7B, 0x08);
  flowRegWrite(0x7F, 0x06); flowRegWrite(0x44, 0x1B);
  flowRegWrite(0x40, 0xBF); flowRegWrite(0x4E, 0x3F);
  flowRegWrite(0x7F, 0x08); flowRegWrite(0x65, 0x20);
  flowRegWrite(0x6A, 0x18);
  flowRegWrite(0x7F, 0x09); flowRegWrite(0x4F, 0xAF);
  flowRegWrite(0x5F, 0x40); flowRegWrite(0x48, 0x80);
  flowRegWrite(0x49, 0x80); flowRegWrite(0x57, 0x77);
  flowRegWrite(0x60, 0x78); flowRegWrite(0x61, 0x78);
  flowRegWrite(0x62, 0x08); flowRegWrite(0x63, 0x50);
  flowRegWrite(0x7F, 0x0A); flowRegWrite(0x45, 0x60);
  flowRegWrite(0x7F, 0x00); flowRegWrite(0x4D, 0x11);
  flowRegWrite(0x55, 0x80); flowRegWrite(0x74, 0x1F);
  flowRegWrite(0x75, 0x1F); flowRegWrite(0x4A, 0x78);
  flowRegWrite(0x4B, 0x78); flowRegWrite(0x44, 0x08);
  flowRegWrite(0x45, 0x50); flowRegWrite(0x64, 0xFF);
  flowRegWrite(0x65, 0x1F);
  flowRegWrite(0x7F, 0x14); flowRegWrite(0x65, 0x60);
  flowRegWrite(0x66, 0x08); flowRegWrite(0x63, 0x78);
  flowRegWrite(0x7F, 0x15); flowRegWrite(0x48, 0x58);
  flowRegWrite(0x7F, 0x07); flowRegWrite(0x41, 0x0D);
  flowRegWrite(0x43, 0x14); flowRegWrite(0x4B, 0x0E);
  flowRegWrite(0x45, 0x0F); flowRegWrite(0x44, 0x42);
  flowRegWrite(0x4C, 0x80);
  flowRegWrite(0x7F, 0x10); flowRegWrite(0x5B, 0x02);
  flowRegWrite(0x7F, 0x07); flowRegWrite(0x40, 0x41);
  flowRegWrite(0x70, 0x00);
  delay(100);
  flowRegWrite(0x32, 0x44);
  flowRegWrite(0x7F, 0x07); flowRegWrite(0x40, 0x40);
  flowRegWrite(0x7F, 0x06); flowRegWrite(0x62, 0xF0);
  flowRegWrite(0x63, 0x00);
  flowRegWrite(0x7F, 0x0D); flowRegWrite(0x48, 0xC0);
  flowRegWrite(0x6F, 0xD5);
  flowRegWrite(0x7F, 0x00); flowRegWrite(0x5B, 0xA0);
  flowRegWrite(0x4E, 0xA8); flowRegWrite(0x5A, 0x50);
  flowRegWrite(0x40, 0x80);
}

/** 读一次运动量：dx/dy 为像素计数，squal 为表面质量（0=无纹理） */
static bool flowReadMotion(int16_t *dx, int16_t *dy, uint8_t *squal) {
  flowRegRead(0x02);                                    // 读 Motion 清锁存
  *squal = flowRegRead(0x07);                           // 表面质量
  *dx = (int16_t)(((uint16_t)flowRegRead(0x04) << 8) | flowRegRead(0x03));
  *dy = (int16_t)(((uint16_t)flowRegRead(0x06) << 8) | flowRegRead(0x05));
  return true;
}
#endif  // kEnableFlow

static bool flowBegin() {
#if kEnableFlow
  // 光流脚位与 IMU 脚位如果撞车，说明板型配置有误：此时宁可放弃光流也不能动 IMU
  #if (kFlowSpiMiso == kSpiMiso) || (kFlowSpiMosi == kSpiMosi) || (kFlowSpiClk == kSpiClk)
    Serial.println(F("[flow] 跳过：光流 SPI 脚位与 IMU 相同，无法共用（检查 config.h 的 kFlowSpi*）"));
    return false;
  #endif
  if (!pinExists(kFlowSpiMiso) || !pinExists(kFlowSpiMosi) || !pinExists(kFlowSpiClk) || !pinCanOutput(kFlowCsPin)) {
    Serial.printf("[flow] 错误：SPI 引脚非法 MISO=%d MOSI=%d CLK=%d CS=%d\n",
                  kFlowSpiMiso, kFlowSpiMosi, kFlowSpiClk, kFlowCsPin);
    return false;
  }

  pinMode(kFlowCsPin, OUTPUT);
  digitalWrite(kFlowCsPin, HIGH);
  // HSPI 挂到光流插座（经典 ESP32 的 HSPI 默认脚位就是 14/12/13/15）
  s_flow_spi.begin(kFlowSpiClk, kFlowSpiMiso, kFlowSpiMosi, kFlowCsPin);
  s_flow_bus_ready = true;

  // 上电复位 + 总线自检
  flowRegWrite(0x3A, 0x5A);
  delay(5);
  const uint8_t chip_id = flowRegRead(0x00);
  const uint8_t chip_id_inv = flowRegRead(0x5F);
  if (chip_id != 0x49 && chip_id_inv != 0xB8) {
    Serial.printf("[flow] 未检测到 PMW3901（ID=0x%02X INV=0x%02X，期望 0x49/0xB8）：检查光流模块是否插好、CS=GPIO%d、3V3 供电\n",
                  chip_id, chip_id_inv, kFlowCsPin);
    s_flow_spi.end();
    s_flow_bus_ready = false;
    return false;
  }

  // 清掉上电后残留的运动寄存器
  flowRegRead(0x02); flowRegRead(0x03); flowRegRead(0x04);
  flowRegRead(0x05); flowRegRead(0x06);
  delay(1);
  flowInitRegisters();

  s_flow_last_ms = millis();
  Serial.printf("[flow] PMW3901 初始化成功（ID=0x%02X，SPI 独立总线 CLK=%d MISO=%d MOSI=%d CS=%d，2 MHz）\n",
                chip_id, kFlowSpiClk, kFlowSpiMiso, kFlowSpiMosi, kFlowCsPin);
  return true;
#else
  return false;
#endif
}

static void flowPoll(uint32_t now) {
#if kEnableFlow
  if (!s_flow_bus_ready) return;
  int16_t dx = 0, dy = 0;
  uint8_t qual = 0;
  if (!flowReadMotion(&dx, &dy, &qual)) return;

  const uint32_t dt_ms = now - s_flow_last_ms;
  s_flow_last_ms = now;
  if (dt_ms == 0 || dt_ms > 200) return;

  g_sensors.flow_dx = dx;   // 原始位移计数（CLI 的 flow 命令）
  g_sensors.flow_dy = dy;

  const float dt = dt_ms / 1000.0f;
  const float rx = (float)dx * kFlowRadPerCount / dt;  // rad/s
  const float ry = (float)dy * kFlowRadPerCount / dt;

  // 高度：低空优先用激光，否则用气压相对高度
  float h = 0.0f;
  if (g_sensors.tof_ok && g_sensors.tof_m > 0.05f) h = g_sensors.tof_m;
  else if (g_sensors.baro_ok) h = g_sensors.baro_alt_m;

  if (h > 0.05f) {
    g_sensors.flow_vx_ms = rx * h;
    g_sensors.flow_vy_ms = ry * h;
  } else {
    // 没有有效高度时无法换算水平速度，清零避免显示陈旧值
    g_sensors.flow_vx_ms = 0.0f;
    g_sensors.flow_vy_ms = 0.0f;
  }
  g_sensors.flow_quality = (float)qual;
  g_sensors.flow_ok = true;
#endif
}

// ============================================================================
// PMW3901 体检：逐组 SPI 参数试探，回答"模块到底有没有回应"
//   光流不识别的原因不止一种：没插好、CS 错、3V3 没供、SPI 模式/速率不兼容、
//   或者模块其实是 PMW3901 的兼容片（ID 不同）。这里把常用几组参数各读一次
//   ID 寄存器并打印原始字节，能直接看出是"完全没回应"还是"有回应但 ID 不符"。
// ============================================================================
#if kEnableFlow
static uint8_t flowReadEx(uint32_t hz, uint8_t mode, uint8_t reg) {
  s_flow_spi.beginTransaction(SPISettings(hz, MSBFIRST, mode));
  digitalWrite(kFlowCsPin, LOW);
  delayMicroseconds(50);
  s_flow_spi.transfer(reg & 0x7F);
  delayMicroseconds(50);
  const uint8_t v = s_flow_spi.transfer(0x00);
  delayMicroseconds(50);
  digitalWrite(kFlowCsPin, HIGH);
  s_flow_spi.endTransaction();
  return v;
}

static void flowWriteEx(uint32_t hz, uint8_t mode, uint8_t reg, uint8_t val) {
  s_flow_spi.beginTransaction(SPISettings(hz, MSBFIRST, mode));
  digitalWrite(kFlowCsPin, LOW);
  delayMicroseconds(50);
  s_flow_spi.transfer(reg | 0x80);
  s_flow_spi.transfer(val);
  delayMicroseconds(50);
  digitalWrite(kFlowCsPin, HIGH);
  s_flow_spi.endTransaction();
}
#endif  // kEnableFlow

void flowProbe() {
  Serial.println(F("──────── 光流体检（SPI 参数试探）────────"));
#if kEnableFlow
  if (!pinExists(kFlowSpiMiso) || !pinExists(kFlowSpiMosi) || !pinExists(kFlowSpiClk) ||
      !pinCanOutput(kFlowCsPin)) {
    Serial.printf("  引脚非法：MISO=%d MOSI=%d CLK=%d CS=%d\n", kFlowSpiMiso, kFlowSpiMosi,
                  kFlowSpiClk, kFlowCsPin);
    return;
  }
  Serial.printf("  引脚：SCK=%d MISO=%d MOSI=%d CS=%d（独立 SPI 总线，IMU 在另一条）\n",
                kFlowSpiClk, kFlowSpiMiso, kFlowSpiMosi, kFlowCsPin);

  pinMode(kFlowCsPin, OUTPUT);
  digitalWrite(kFlowCsPin, HIGH);
  s_flow_spi.begin(kFlowSpiClk, kFlowSpiMiso, kFlowSpiMosi, kFlowCsPin);
  s_flow_bus_ready = true;
  delay(5);

  static const uint32_t freqs[] = {2000000, 1000000, 4000000, 8000000};
  static const uint8_t modes[] = {SPI_MODE3, SPI_MODE3, SPI_MODE3, SPI_MODE3};
  bool any_ok = false;
  uint8_t good_hz_idx = 0;

  for (uint8_t i = 0; i < 4; i++) {
    // 每换一组参数先软复位（0x3A=0x5A），否则模块可能停在上一次的坏状态里
    flowWriteEx(freqs[i], modes[i], 0x3A, 0x5A);
    delay(5);
    const uint8_t id = flowReadEx(freqs[i], modes[i], 0x00);
    const uint8_t id_inv = flowReadEx(freqs[i], modes[i], 0x5F);
    const uint8_t motion = flowReadEx(freqs[i], modes[i], 0x02);
    const bool ok = (id == 0x49) || (id_inv == 0xB8);
    if (ok && !any_ok) {
      any_ok = true;
      good_hz_idx = i;
    }
    Serial.printf("  %7lu Hz MODE%u → ID=0x%02X INV=0x%02X MOTION=0x%02X %s\n",
                  (unsigned long)freqs[i], modes[i] == SPI_MODE3 ? 3 : 0, id, id_inv, motion,
                  ok ? "✅ 命中 PMW3901" : "（无有效 ID）");
  }

  if (any_ok) {
    flowWriteEx(freqs[good_hz_idx], modes[good_hz_idx], 0x3A, 0x5A);
    delay(5);
    flowInitRegisters();   // 用可用速率重新走一遍原厂初始化
    s_flow_last_ms = millis();
    g_sensors.flow_ok = true;
    Serial.printf("  已按 %lu Hz 重新初始化，光流可用\n", (unsigned long)freqs[good_hz_idx]);
  } else {
    s_flow_spi.end();
    s_flow_bus_ready = false;
    g_sensors.flow_ok = false;
    Serial.println(F("  结论：四组参数都读不到有效 ID → 模块没插好 / 3V3·GND 未供电 / CS 或 MISO 接错 / 模块损坏"));
    Serial.println(F("        若 4 行 ID 都是 0x00 或 0xFF，基本可判定为「没有任何芯片在应答」"));
  }
#else
  Serial.println(F("  当前固件未启用光流（kEnableFlow=0）"));
#endif
}

// ============================================================================
// 对外接口
// ============================================================================
void sensorsBegin() {
  g_sensors = SensorState();

  // 先确认传感器 I2C 引脚可用（经典 ESP32 上可能是 Flash 脚），不可用就整体跳过
  const bool i2c_pins_ok = pinExists(kSensorI2cSda) && pinExists(kSensorI2cScl) &&
                           !pinIsSystemBus(kSensorI2cSda) && !pinIsSystemBus(kSensorI2cScl);
  if (!i2c_pins_ok) {
    Serial.printf("[sensors] 警告：传感器 I2C 引脚 SDA=%d SCL=%d 在当前芯片上不可用，已跳过气压计/磁罗盘\n",
                  (int)(kSensorI2cSda), (int)(kSensorI2cScl));
  }
  const bool tof_pins_ok = pinExists(kTofI2cSda) && pinExists(kTofI2cScl) &&
                           !pinIsSystemBus(kTofI2cSda) && !pinIsSystemBus(kTofI2cScl);
  if (!tof_pins_ok) {
    Serial.printf("[sensors] 警告：激光 I2C 引脚 SDA=%d SCL=%d 在当前芯片上不可用，已跳过 VL53L1X\n",
                  (int)(kTofI2cSda), (int)(kTofI2cScl));
  }

#if kEnableBaro || kEnableMag
  if (i2c_pins_ok) {
    SENSOR_I2C.begin(kSensorI2cSda, kSensorI2cScl, kSensorI2cHz);
    delay(10);
  }
#endif
#if kEnableTof && (kTofI2cBus != kSensorI2cBus)
  if (tof_pins_ok) {   // 激光单独一条总线时才需要 begin（同一总线上面已经 begin 过）
    TOF_I2C.begin(kTofI2cSda, kTofI2cScl, kSensorI2cHz);
    delay(10);
  }
#endif

#if kEnableBaro
  g_sensors.baro_ok = i2c_pins_ok ? baroBegin() : false;
#endif
#if kEnableMag
  g_sensors.mag_ok = i2c_pins_ok ? magBegin() : false;
#endif
#if kEnableTof
  g_sensors.tof_ok = tof_pins_ok ? tofBegin() : false;
  #if defined(HAVE_VL53L1X_LIB)
  if (tof_pins_ok && !g_sensors.tof_ok) {
    Serial.printf("[tof] VL53L1X 初始化失败：I2C%d（SDA=%d SCL=%d）地址 0x29 无应答，"
                  "检查模块是否插好、3V3/GND 是否通电\n",
                  (int)(kTofI2cBus), (int)(kTofI2cSda), (int)(kTofI2cScl));
  } else if (g_sensors.tof_ok) {
    Serial.printf("[tof] VL53L1X 初始化成功（I2C%d  SDA=%d SCL=%d  短距模式 连续测量）\n",
                  (int)(kTofI2cBus), (int)(kTofI2cSda), (int)(kTofI2cScl));
  }
  #endif
#endif
#if kEnableFlow
  // 光流插座的 MISO 在部分板子上落在 GPIO12（MTDI 捆扎脚）。这里只能提示，
  // 因为捆扎电平在「复位瞬间」就被采样了，固件再怎么配也来不及补救。
  #if (kFlowSpiMiso == 12)
  Serial.println(F("[flow] 注意：光流 MISO = GPIO12（MTDI 捆扎脚）。插上模块后若串口刷屏"));
  Serial.println(F("       \"invalid header: 0xffffffff\" 并无限重启，说明 Flash 被切到 1.8V ——"));
  Serial.println(F("       需烧 eFuse 锁 3.3V，或给 MISO 加 10k 下拉 + 串 330Ω（见 Docs 里 eFuse 方案）。"));
  #endif
  g_sensors.flow_ok = flowBegin();
#endif

  Serial.printf("[sensors] baro=%d mag=%d tof=%d flow=%d\n",
                (int)g_sensors.baro_ok, (int)g_sensors.mag_ok,
                (int)g_sensors.tof_ok, (int)g_sensors.flow_ok);
  if (!g_sensors.baro_ok && !g_sensors.tof_ok) {
    Serial.println("[sensors] 无可用高度源：定高功能不可用");
  }
}

void sensorsUpdate() {
  // 气压零位校准请求由主循环消费（避免 Web 任务与传感器轮询并发访问 I2C/静态变量）
  if (g_baro_cal_request) {
    g_baro_cal_request = false;
    sensorsResetBaroBaseline();
  }

  const uint32_t now = millis();

#if kEnableBaro
  if (g_sensors.baro_ok) baroPoll();
#endif

  static uint32_t last_mag = 0, last_tof = 0, last_flow = 0;

#if kEnableMag
  if (g_sensors.mag_ok && (now - last_mag) >= 50) {   // 20 Hz
    last_mag = now;
    magPoll();
  }
#endif
#if kEnableTof
  if (g_sensors.tof_ok && (now - last_tof) >= 50) {   // 20 Hz
    last_tof = now;
    tofPoll();
  }
#endif
#if kEnableFlow
  if (g_sensors.flow_ok && (now - last_flow) >= 20) { // 50 Hz
    last_flow = now;
    flowPoll(now);
  }
#endif
}

void sensorsResetBaroBaseline() {
#if kEnableBaro
  s_baro_p0_pa = 0.0f;
  s_baro_base_count = 0;
  s_baro_base_sum = 0.0f;
  s_baro_lpf_init = false;
  g_sensors.baro_alt_m = 0.0f;
  setStatusMsg("BARO CAL");
#endif
}
