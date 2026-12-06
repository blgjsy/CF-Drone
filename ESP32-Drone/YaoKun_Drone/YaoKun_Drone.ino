/**
 * @file YaoKun_Drone.ino
 * @brief 耀坤飞控主程序 -主入口
 * @version 1.2 (20261031) 新板扩展：MS5611 / QMC5883L / VL53L1X / PMW3901 / ELRS
 * @brief 淘宝店: 耀坤智联 https://shop35432590.taobao.com/
 * @brief 提供本项目所需电子元器件套件，基础元件仅需9.9元 ； 
 * @brief 哔哩哔哩B站：耀坤智联 ； 
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 *
 * 本文件包含：系统初始化、主循环、WiFi/Web服务器启动、姿态控制循环(controlStep)、
 * 电压监测与告警、校准辅助函数（状态管理）、电池电压读取等。
 * 其他功能（遥控指令、WebSocket命令、PID参数存储、故障保护、遥测发送等）已拆分至独立模块。
 * 
 * 编译前请确保以下文件存在且正确：
 *   - drone_types.h     (类型、枚举、跨模块声明)
 *   - config.h          (硬件引脚和系统常量)
 *   - drone_led.h       (LED 驱动头文件)
 *   - drone_buzzer.h    (蜂鸣器驱动头文件)
 *   - drone_imu.h       (IMU 驱动类声明)
 *   - drone_pid.h       (PID 类)
 *   - hardware.ino      (硬件实现)
 *   - storage.ino       (参数存储模块)
 *   - control.ino       (飞控控制算法)
 *   - failsafe.ino      (故障保护与解锁状态机)
 *   - telemetry.ino     (遥测数据发送模块)
 *   - rc.ino            (遥控指令存储与WebSocket 命令处理)  
 *   - drone_web_ui.h    (网页界面)
 *   - sensors.ino       (新板传感器：MS5611 / QMC5883L / VL53L1X / PMW3901)
 *   - alt_hold.ino      (气压/激光定高)
 *   - rc_ext.ino        (ELRS CRSF 实体遥控 + 控制优先级)
 *   - cli.ino           (串口命令行接口)
 */

#include <Arduino.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <math.h>
#include <string.h>
#include <esp_system.h>   // esp_reset_reason()：启动时打印上次复位原因

// 【欠压复位(brownout)禁用】—— 参考耀坤整理版 flix 的 power.ino 同款机制：
//   1S 锂电 + LDO 的压差余量很小，"即将离地"时四颗电机同时满载，浪涌电流会把
//   3.3V 轨拉塌；ESP32-S3 内部欠压检测（阈值约 2.43V，寄存器硬件层）一旦触发
//   就强制芯片复位 = 飞机在空中重启 = 必炸机。固件软件层拦不住它，只能在上电
//   早期把 RTC 控制器里的 brownout 使能位清掉。
//   ⚠️ 副作用：真欠压时芯片不再复位，可能跑到电压低于电池安全线——
//   三级蜂鸣告警（updateVoltageAlert）仍在，落不落地由飞手判断。
//   踩坑记录（2026-10-23）：地面推油即将离地必重启、手上推大油门不重启，
//   即此 brownout 触发的典型症状；关掉后复测通过。
#include <soc/soc.h>             // ESP32-S3 寄存器底层定义
#include <soc/rtc_cntl_reg.h>    // RTC 控制器寄存器（brownout 使能位在这里）
#include <esp32-hal-ledc.h>
#include "drone_types.h"
#include "config.h"

// ============================================================================
// 包含其他模块头文件
// ============================================================================
#include "drone_led.h"       // LED 驱动（红绿蓝）
#include "drone_buzzer.h"    // 蜂鸣器驱动
#include "drone_pid.h"       // PID 控制器类
#include "drone_imu.h"       // IMU 驱动类声明
#include "drone_web_ui.h"    // 静态网页
#include "espnow_proto.h"    // ESP-NOW 250 字节链路端点（espnow_link.cpp）

// ============================================================================
// RC 遥控指令存储（临界区保护）
// ============================================================================
bool g_websocket_connected = false;   // WebSocket 连接标志（控制蓝色LED）

// ============================================================================
// 串口 CLI 与主循环时基
// ============================================================================
volatile float g_control_dt = 0.0f;         // 最近一次控制周期（秒），CLI 显示用
volatile bool g_loop_timing_reset = false;  // 阻塞操作（NVS/校准）后请求主循环重同步时基

// ============================================================================
// 调试 / 诊断数据（供串口 CLI 的 imu / time / sys 等命令使用）
// ============================================================================
ImuSample g_last_imu = {};                  // 最近一次 IMU 样本
volatile uint32_t g_imu_last_ok_ms = 0;      // 最近一次成功读取 IMU 的时刻（0 = 还没读到过）
volatile float g_dt_min = 0.0f;             // 控制周期最小值（秒）
volatile float g_dt_max = 0.0f;             // 控制周期最大值（秒）
volatile float g_dt_sum = 0.0f;             // 控制周期累计（秒，用于求平均）
volatile uint32_t g_loop_count = 0;         // 控制循环计数

// ============================================================================
// 全局变量（飞控状态、PID 对象、传感器数据等）
// ============================================================================
static AsyncWebServer g_server(80);            // HTTP 服务器
AsyncWebSocket g_ws("/ws");             // WebSocket 对象
static ImuDriver g_imu;                        // IMU 驱动（自动检测 MPU6050/6500）
static bool g_imu_ok = false;                  // IMU 是否初始化成功（失败则进入安全模式，不再跑控制循环）
static MadgwickImu g_ahrs_madgwick;            // Madgwick 姿态解算器
static MahonyImu g_ahrs_mahony;                // Mahony 姿态解算器
static uint32_t g_stationary_start_ms = 0;     // 静止开始时间（用于自动水平校准）

float g_roll_deg = 0.0f, g_pitch_deg = 0.0f, g_yaw_deg = 0.0f;  // 当前姿态（度）
static bool g_comp_init = false;       // 互补滤波是否已初始化
static float g_comp_roll_deg=0, g_comp_pitch_deg=0, g_comp_yaw_deg=0; // 互补滤波姿态
bool g_takeoff_sounded = false;  // 是否已播放起飞音效
// 电压告警相关
static uint8_t g_voltage_alert_level = 0;   // 0=正常,1=低,2=严重,3=危急
static uint32_t g_last_voltage_check_ms = 0;

static volatile uint8_t g_cal_request = CAL_REQ_NONE;       // 校准请求
static portMUX_TYPE g_calMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t g_cal_state = CAL_STATE_IDLE;               // 校准状态
static uint32_t g_cal_state_until_ms = 0;                  // 校准状态结束时间
char g_status_msg[96] = "";                         // 状态消息
void setStatusMsg(const char *msg);
void setStatusMsgFs(uint8_t reason);

// ============================================================================
// 辅助函数声明（实现见本文件末尾）
// ============================================================================
static void wifiStartAp();
static void webServerStart();
static void updateVoltageAlert();
static void applyVoltageLed();
static void controlStep(float dt);


// ============================================================================
// 电池电压读取
// ============================================================================
float readVbatt() {
  static bool s_vbatt_unavailable = false;   // 读不到有效电压后不再反复读，避免刷屏与误告警
  if (s_vbatt_unavailable) return NAN;
  if (kVbattAdcPin < 0 || !pinExists(kVbattAdcPin)) {
    s_vbatt_unavailable = true;
    return NAN;
  }
#if defined(ARDUINO_ARCH_ESP32)
  const uint32_t mv = analogReadMilliVolts(kVbattAdcPin);
  const float v = ((float)mv / 1000.0f) * kVbattDividerRatio;
  // 经典 ESP32 的 ADC2 与 WiFi 冲突时会读回 0；未接电池也是 0。
  // 低于 1V 一律视为「不可用」，避免误触发低电压告警。
  if (v < 1.0f) {
    s_vbatt_unavailable = true;
    Serial.println("[power] 警告：电池电压读取无效（未接电池或 ADC 与 WiFi 冲突），后续不再读取");
    return NAN;
  }
  return v;
#else
  s_vbatt_unavailable = true;
  return NAN;
#endif
}

// ============================================================================
// 校准相关函数
// ============================================================================
void requestCalibration(uint8_t req) {
  portENTER_CRITICAL(&g_calMux);
  if (g_cal_request == CAL_REQ_NONE) g_cal_request = req;
  portEXIT_CRITICAL(&g_calMux);
}

static uint8_t takeCalibrationRequest() {
  uint8_t req = CAL_REQ_NONE;
  portENTER_CRITICAL(&g_calMux);
  req = g_cal_request;
  g_cal_request = CAL_REQ_NONE;
  portEXIT_CRITICAL(&g_calMux);
  return req;
}

static void setCalState(uint8_t state, uint32_t hold_ms) {
  g_cal_state = state;
  if (hold_ms > 0) g_cal_state_until_ms = millis() + hold_ms;
  else g_cal_state_until_ms = 0;
}

static void updateCalState(uint32_t now_ms) {
  if (g_cal_state_until_ms == 0) return;
  if ((int32_t)(now_ms - g_cal_state_until_ms) >= 0) {
    g_cal_state = CAL_STATE_IDLE;
    g_cal_state_until_ms = 0;
  }
}

void setStatusMsg(const char *msg) {
  if (msg == nullptr) g_status_msg[0] = '\0';
  else { strncpy(g_status_msg, msg, sizeof(g_status_msg)-1); g_status_msg[sizeof(g_status_msg)-1] = '\0'; }
  logEvent(msg);   // 所有状态变化自动进事件日志（串口 log 命令可查）
}

void setStatusMsgFs(uint8_t reason) {
  if (reason == FS_NONE) setStatusMsg("DISARMED");
  else { char buf[64]; snprintf(buf, sizeof(buf), "FAILSAFE: %s", failSafeLabel(reason)); setStatusMsg(buf); }
}

/**
 * @brief 用当前加速度计读数重新对准姿态（CLI 的 reset 命令，需上锁）
 *
 * 为什么需要：姿态估计漂移或做过长时间静止积分后，可以用它把「当前姿态」
 * 重新定义为水平，而不必重启飞控。上锁后才允许调用。
 */
void resetAttitudeEstimate() {
  float ar = 0.0f, ap = 0.0f;
  accelToRollPitchDeg(g_last_imu, &ar, &ap);
  if (!isFinitef(ar) || !isFinitef(ap)) { ar = 0.0f; ap = 0.0f; }

  g_ahrs_madgwick.setEulerDeg(ar, ap, 0.0f);
  g_ahrs_mahony.reset();
  g_ahrs_mahony.setEulerDeg(ar, ap, 0.0f);

  g_comp_init = true;
  g_comp_roll_deg = ar;
  g_comp_pitch_deg = ap;
  g_comp_yaw_deg = 0.0f;

  g_roll_deg = ar - g_level_roll_offset_deg;
  g_pitch_deg = ap - g_level_pitch_offset_deg;
  g_yaw_deg = 0.0f;

  resetAllPid();
  setStatusMsg("ATT RESET");
}

/** @brief 当前电压告警等级（0=正常 1=低 2=严重 3=危急），供串口 CLI 的 pw/led 命令显示 */
uint8_t voltageAlertLevel() { return g_voltage_alert_level; }

// ============================================================================
// WiFi 与 Web 服务器
// ============================================================================
static void wifiStartAp() {
  WiFi.mode(WIFI_AP);
  // 发射功率：19.5 dBm 的峰值电流能到 300 mA 以上，劣质 3V3 会被拉出欠压窗口
  // （典型现象：开机一切正常，网页连上一会儿后 IMU 掉线、寄存器全读 0x00）。
  // 室内 11 dBm 足够覆盖，峰值电流大约减半。
  WiFi.setTxPower((wifi_power_t)(kWiFiTxPowerDbm * 4));   // Arduino 的枚举是 0.25 dBm 步进
  WiFi.softAP(kApSsid, kApPass);
  delay(100);
  Serial.print("AP IP: "); Serial.print(WiFi.softAPIP());
  Serial.printf("  (TX %d dBm)\n", (int)kWiFiTxPowerDbm);
}

static void webServerStart() {
  g_ws.onEvent(onWsEvent);
  g_server.addHandler(&g_ws);
  g_server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send_P(200, "text/html", kIndexHtml);
  });
  g_server.on("/health", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "text/plain", "OK");
  });
  g_server.begin();
}

// ============================================================================
// 电压告警更新函数（根据电压等级控制蜂鸣器）
// ============================================================================
static void updateVoltageAlert() {
  float vbatt = readVbatt();
  if (!isFinitef(vbatt)) {
    if (g_voltage_alert_level != 0) {
      g_voltage_alert_level = 0;
      buzzerStopLoop();
    }
    return;
  }
  uint8_t new_level = 0;
  // 1S 电池阈值（满电4.2V）
  if (vbatt < 3.3f) new_level = 3;
  else if (vbatt < 3.5f) new_level = 2;
  else if (vbatt < 3.7f) new_level = 1;
  else new_level = 0;
  if (new_level != g_voltage_alert_level) {
    g_voltage_alert_level = new_level;
    buzzerStopLoop();
    if (new_level > 0) {
      switch (new_level) {
        case 1: buzzerPlay(BUZ_VOLT_ALERT_SLOW); break;
        case 2: buzzerPlay(BUZ_VOLT_ALERT_MED); break;
        case 3: buzzerPlay(BUZ_VOLT_ALERT_FAST); break;
      }
    }
  }
}

// ============================================================================
// 电压告警 LED 覆盖函数（覆盖原有红绿蓝LED显示）
// ============================================================================
static void applyVoltageLed() {
  if (g_voltage_alert_level == 0) return;
  uint32_t now_ms = millis();
  bool red_on = false, green_on = false, blue_on = false;
  switch (g_voltage_alert_level) {
    case 1:  // 蓝色慢闪
      blue_on = (now_ms % 1000) < 500;
      break;
    case 2:  // 绿色慢闪
      green_on = (now_ms % 1000) < 500;
      break;
    case 3:  // 红绿蓝快闪
      red_on = green_on = blue_on = (now_ms % 500) < 250;
      break;
  }
  if (!g_leds_ok) return;   // LED 引脚不可用（如经典 ESP32 搭 S3 板型）时不做任何写操作
  // 统一走 drone_led.h 的合成层：三灯板型各写各的，单灯板型（火龙果 2.0）合成到一颗灯
  setVoltageLeds(red_on, green_on, blue_on);
}

// ============================================================================
// 核心控制循环（姿态解算、PID、混控）
// ============================================================================
static void controlStep(float dt) {
  g_control_dt = dt;   // 供串口 CLI 显示控制频率
  // 控制周期统计（CLI 的 time 命令）
  g_loop_count = g_loop_count + 1;   // 不用 ++：C++20 对 volatile 自增已废弃
  g_dt_sum += dt;
  if (g_dt_min <= 0.0f || dt < g_dt_min) g_dt_min = dt;
  if (dt > g_dt_max) g_dt_max = dt;
  applyTuningsIfDirty();
  RuntimeConfig cfg;
  FilterMode imu_mode = kFilterMode;
  portENTER_CRITICAL(&g_cfgMux);
  cfg = g_config;
  imu_mode = g_filter_mode;
  portEXIT_CRITICAL(&g_cfgMux);
  RcCommand rc = getRcCommand();
  const uint32_t now_ms = millis();
  updateCalState(now_ms);
  const uint32_t cmd_age_ms = (rc.last_ms == 0) ? 0xFFFFFFFFUL : (now_ms - rc.last_ms);

  // 处理紧急停止请求
  bool kill = false; uint8_t kill_reason = FS_KILL;
  portENTER_CRITICAL(&g_killMux);
  if (g_kill_pending) { kill = true; kill_reason = g_kill_reason; g_kill_pending = false; }
  portEXIT_CRITICAL(&g_killMux);
  if (kill) {
    buzzerPlay(BUZ_KILL);   //蜂鸣器报警：紧急停止 (KILL)	收到 kill 请求，BUZ_KILL（专用）
    disarmNow(kill_reason);
    g_led_mode = LED_FAILSAFE;
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 电机测试模式优先
  MotorTestState mt;
  if (getMotorTestState(&mt)) {
    if (mt.until_ms != 0 && (int32_t)(now_ms - mt.until_ms) >= 0) { stopMotorTest(); motorsWriteAll(0,0,0,0); }
    else {
      float m0=0,m1=0,m2=0,m3=0;
      switch(mt.index) {
        case 0: m0=mt.throttle; break;
        case 1: m1=mt.throttle; break;
        case 2: m2=mt.throttle; break;
        case 3: m3=mt.throttle; break;
      }
      motorsWriteAll(m0,m1,m2,m3);
      g_led_mode = LED_DISARMED;
      char msg[48]; snprintf(msg, sizeof(msg), "MOTOR TEST: %s", motorIndexLabel(mt.index));
      setStatusMsg(msg);
      sendTelemetry(dt, rc, cmd_age_ms, cfg);
    }
    return;
  }

  // 时间有效性检查
  if (dt <= 0.0f || dt > kDtMaxSec) {
    disarmNow(FS_DT_LIMIT);  
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);    //故障报警① dt 超限 
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 读取 IMU 数据
  ImuSample s;
  if (!g_imu.read(&s)) {
    disarmNow(FS_IMU_FAIL);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警② IMU 读取失败
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }
  g_last_imu = s;   // 供串口 CLI 的 imu 命令查看原始数据
  g_imu_last_ok_ms = millis();   // 供 st 判断 IMU 是否已经停止更新（掉压/接触不良的头号症状）

  const float gx_rads = s.gx_dps * (float)M_PI / 180.0f;
  const float gy_rads = s.gy_dps * (float)M_PI / 180.0f;
  const float gz_rads = s.gz_dps * (float)M_PI / 180.0f;

  // 计算加速度计信任度（用于自适应滤波器）
  float acc_trust = 0.0f;
  const float acc_norm = sqrtf(s.ax_g*s.ax_g + s.ay_g*s.ay_g + s.az_g*s.az_g);
  if (isFinitef(acc_norm)) {
    const float dev = fabsf(acc_norm - 1.0f);
    if (kAccTrustLo > kAccTrustHi) acc_trust = (kAccTrustLo - dev) / (kAccTrustLo - kAccTrustHi);
    else acc_trust = (dev <= kAccTrustHi) ? 1.0f : 0.0f;
    acc_trust = clampf(acc_trust, 0.0f, 1.0f);
  }

  // 滤波器模式切换（保持姿态连续）
  static FilterMode active_mode = kFilterMode;
  if (imu_mode != active_mode) {
    float r0=0,p0=0,y0=0;
    if (active_mode == FILTER_MADGWICK) g_ahrs_madgwick.getEulerDeg(&r0,&p0,&y0);
    else if (active_mode == FILTER_MAHONY) g_ahrs_mahony.getEulerDeg(&r0,&p0,&y0);
    else { r0=g_comp_roll_deg; p0=g_comp_pitch_deg; y0=g_comp_yaw_deg; }
    g_ahrs_madgwick.setEulerDeg(r0,p0,y0);
    g_ahrs_mahony.reset(); g_ahrs_mahony.setEulerDeg(r0,p0,y0);
    g_comp_init=true; g_comp_roll_deg=r0; g_comp_pitch_deg=p0; g_comp_yaw_deg=y0;
    active_mode = imu_mode;
  }

  // 姿态解算
  float roll_raw=0, pitch_raw=0, yaw_raw=0;
  if (active_mode == FILTER_MADGWICK) {
    float beta_use = kMadgwickBetaMin + acc_trust * (kMadgwickBetaMax - kMadgwickBetaMin);
    beta_use = clampf(beta_use, kMadgwickBetaMin, kMadgwickBetaMax);
    g_ahrs_madgwick.setBeta(beta_use);
    g_ahrs_madgwick.update(gx_rads, gy_rads, gz_rads, s.ax_g, s.ay_g, s.az_g, dt);
    g_ahrs_madgwick.getEulerDeg(&roll_raw, &pitch_raw, &yaw_raw);
  } else if (active_mode == FILTER_MAHONY) {
    g_ahrs_mahony.update(gx_rads, gy_rads, gz_rads, s.ax_g, s.ay_g, s.az_g, dt, acc_trust);
    g_ahrs_mahony.getEulerDeg(&roll_raw, &pitch_raw, &yaw_raw);
  } else {
    float acc_roll=0, acc_pitch=0;
    accelToRollPitchDeg(s, &acc_roll, &acc_pitch);
    if (!g_comp_init || !isFinitef(g_comp_roll_deg)) {
      g_comp_roll_deg=acc_roll; g_comp_pitch_deg=acc_pitch; g_comp_yaw_deg=0; g_comp_init=true;
    } else {
      g_comp_roll_deg += s.gx_dps * dt;
      g_comp_pitch_deg += s.gy_dps * dt;
      g_comp_yaw_deg += s.gz_dps * dt;
      const float alpha_use = clampf(1.0f - (1.0f - kCompAlpha) * acc_trust, kCompAlpha, 1.0f);
      g_comp_roll_deg = alpha_use * g_comp_roll_deg + (1.0f - alpha_use) * acc_roll;
      g_comp_pitch_deg = alpha_use * g_comp_pitch_deg + (1.0f - alpha_use) * acc_pitch;
    }
    roll_raw = g_comp_roll_deg; pitch_raw = g_comp_pitch_deg; yaw_raw = g_comp_yaw_deg;
  }

  if (!isFinitef(roll_raw) || !isFinitef(pitch_raw) || !isFinitef(yaw_raw)) {
    disarmNow(FS_IMU_FAIL);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警③	姿态解算无效	roll_raw/pitch_raw/yaw_raw 非有限值
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 静态状态检测（用于自动水平校准）
  const bool stationary_now = isImuStationary(s);
  if (!g_armed && stationary_now) { if (g_stationary_start_ms == 0) g_stationary_start_ms = now_ms; } else g_stationary_start_ms = 0;
  float use_roll = roll_raw, use_pitch = pitch_raw;
  if (!g_armed && g_stationary_start_ms != 0 && (now_ms - g_stationary_start_ms) >= kRelevelHoldMs) {
    float acc_roll=0, acc_pitch=0; accelToRollPitchDeg(s, &acc_roll, &acc_pitch);
    if (isFinitef(acc_roll) && isFinitef(acc_pitch)) {
      use_roll = acc_roll; use_pitch = acc_pitch;
      g_ahrs_madgwick.setEulerDeg(use_roll, use_pitch, yaw_raw);
      g_ahrs_mahony.reset(); g_ahrs_mahony.setEulerDeg(use_roll, use_pitch, yaw_raw);
      g_comp_init=true; g_comp_roll_deg=use_roll; g_comp_pitch_deg=use_pitch; g_comp_yaw_deg=yaw_raw;
    }
  }

  // 处理校准请求
  const uint8_t cal_req = takeCalibrationRequest();
  if (cal_req != CAL_REQ_NONE) {
    if (g_armed) {
      setCalState(CAL_STATE_FAIL, 1500);
    }
    else if (cal_req == CAL_REQ_LEVEL) {
      g_level_roll_offset_deg = use_roll;
      g_level_pitch_offset_deg = use_pitch;
      saveTunings();
      setCalState(CAL_STATE_LEVEL, 1500);
      buzzerPlay(BUZ_TRIPLE_BEEP);
    }
    else if (cal_req == CAL_REQ_GYRO) {
      motorsWriteAll(0, 0, 0, 0);
      g_imu.calibrateGyro(500, 2);
      g_loop_timing_reset = true;   // 校准阻塞约 1 秒，重同步时基避免误报 DT_LIMIT
      setCalState(CAL_STATE_GYRO, 1500);
      buzzerPlay(BUZ_DOUBLE_BEEP);
    }
  }

  // 应用水平校准偏置
  g_roll_deg = use_roll - g_level_roll_offset_deg;
  g_pitch_deg = use_pitch - g_level_pitch_offset_deg;
  g_yaw_deg = yaw_raw - g_level_yaw_offset_deg;

  // 调试输出（每秒 100 次姿态）
  if (kEnableSerialAttDebug) {
    static uint32_t last_serial_ms=0;
    if ((now_ms - last_serial_ms) >= 10) { last_serial_ms=now_ms; Serial.printf("ATT,%.2f,%.2f,%.2f\n", g_roll_deg, g_pitch_deg, g_yaw_deg); }
  }

  // 倾斜保护
  if (fabsf(g_roll_deg) > cfg.tilt_disarm_deg || fabsf(g_pitch_deg) > cfg.tilt_disarm_deg) {
    disarmNow(FS_TILT_LIMIT);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警④ 倾斜保护：横滚/俯仰超过 tilt_disarm_deg
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 遥控超时保护
  if (rc.last_ms != 0 && cmd_age_ms > cfg.cmd_timeout_ms) {
    disarmNow(FS_CMD_TIMEOUT);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警⑤ 遥控超时：cmd_age_ms > cfg.cmd_timeout_ms 成立
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 更新解锁状态
  updateArmingState(rc, now_ms);
  if (!g_armed) { g_led_mode = (rc.arm_request && !g_arm_inhibit) ? LED_ARMING : LED_DISARMED; sendTelemetry(dt, rc, cmd_age_ms, cfg); return; }
  g_led_mode = LED_ARMED;

  // 【定高】先推进定高状态机，再决定本周期使用的油门：
  //   定高生效 → 用定高控制器输出（忽略手动油门）；
  //   否则     → 用摇杆油门。
  //   退出定高的当拍立即回落到手动油门，不会出现油门跳变。
  altHoldUpdate(dt, rc);
  const bool ah_on = altHoldEngaged();
  const float throttle = ah_on ? altHoldThrottle() : clampf(rc.throttle, 0.0f, 1.0f);

  // 油门极低时强制停转（定高生效时由定高控制器接管，不受油门杆影响）
  if (!ah_on && throttle <= kArmThrottleMax) {
    motorsWriteAll(0.0f, 0.0f, 0.0f, 0.0f);
    resetAllPid();
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 起飞音效触发（首次推油门）
  if (!g_takeoff_sounded && throttle > kArmThrottleMax) {
    g_takeoff_sounded = true;
    buzzerPlay(BUZ_TAKEOFF);
  }

  // 计算控制量
  const float roll_sp_deg = rc.roll * cfg.max_angle_deg;
  const float pitch_sp_deg = rc.pitch * cfg.max_angle_deg;
  const float yaw_rate_sp_dps = rc.yaw * cfg.max_yaw_rate_dps;

  // 角度环（外环）输出期望角速度
  const float roll_rate_sp_dps = g_roll_angle_pid.update(roll_sp_deg - g_roll_deg, dt);
  const float pitch_rate_sp_dps = g_pitch_angle_pid.update(pitch_sp_deg - g_pitch_deg, dt);

  // 扭矩缩放（低油门时保持操控性）
  const float torque_scale = clampf(cfg.torque_scale_min + throttle * cfg.torque_scale_slope, 0.0f, 1.0f);

  // 角速度环（内环）输出归一化扭矩
  float roll_torque = g_roll_rate_pid.update(roll_rate_sp_dps - s.gx_dps, dt) * torque_scale;
  float pitch_torque = g_pitch_rate_pid.update(pitch_rate_sp_dps - s.gy_dps, dt) * torque_scale;
  float yaw_torque = g_yaw_rate_pid.update(yaw_rate_sp_dps - s.gz_dps, dt) * torque_scale;

  if (!isFinitef(roll_torque) || !isFinitef(pitch_torque) || !isFinitef(yaw_torque)) {
    disarmNow(FS_IMU_FAIL);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警⑥ PID 计算异常：roll_torque/pitch_torque/yaw_torque 非有限值
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // X 型混控（油门 + 横滚 + 俯仰 + 偏航）
  // ⚠️ 偏航项必须先乘 kYawTorqueSign 再进混控（详见 config.h 该常量处的说明）：
  //    本机电机实测布局（左前CW/右前CCW/左后CCW/右后CW）与混控默认约定
  //    （左前CCW/右前CW/右后CCW/左后CW）整体相反，不翻转符号 yaw 环即正反馈，
  //    表现为"起飞后加速自旋 → 螺旋升天"（2026-10-23 实测踩坑）。
  //    翻转点选在 PID 输出之后：杆向语义不变，网页摇杆/SBUS/gz 反馈零改动。
  float yaw_t = yaw_torque * kYawTorqueSign;
  float m0 = throttle + roll_torque + pitch_torque - yaw_t;   // 左前
  float m1 = throttle - roll_torque + pitch_torque + yaw_t;   // 右前
  float m2 = throttle - roll_torque - pitch_torque - yaw_t;   // 右后
  float m3 = throttle + roll_torque - pitch_torque + yaw_t;   // 左后

  // 限幅并输出
  m0 = clampf(m0,0,1); m1 = clampf(m1,0,1); m2 = clampf(m2,0,1); m3 = clampf(m3,0,1);
  motorsWriteAll(m0,m1,m2,m3);

  // 发送遥测
  sendTelemetry(dt, rc, cmd_age_ms, cfg);
}

// ============================================================================
// 系统初始化与主循环
// ============================================================================

/**
 * @brief 打印固件身份横幅（开机 IDENTITY）
 *
 * 用途：
 *   1) 用户接上串口（115200，原生 USB-CDC）一眼确认烧的是哪个版本；
 *   2) 作为发布固件的"指纹"之一 —— 版本/编译时间都打印在串口里，
 *      配合发布包《指纹与烧录说明》可唯一确定固件来源。
 *
 * 参数：无。返回：无。
 * 调用时机：setup() 最开头（Serial.begin 之后），保证横幅是开机第一屏，
 *           不会被后续校准日志冲掉。
 *
 * 为什么用 FK_ID_* 宏而不是把字符串写死在这里：
 *   版本号等数据源统一收敛在 config.h 第零部分，发新版只改那一处，
 *   横幅和文档自动同步，避免"代码是 v1.1、横幅还打 v1.0"的漂移。
 */
static void printIdentity() {
  // 拼接写在 F() 括号里面：相邻字符串字面量在预处理期合并成一条，
  // 整条仍放进 flash（PROGMEM），不占 RAM。F() 展开后是指针，不能与字面量相加，
  // 所以绝不能写成 F("...") FK_ID_NAME 的形式。
  Serial.println(F("IDENTITY: ============================================"));
  Serial.println(F("IDENTITY:   " FK_ID_NAME));
  Serial.println(F("IDENTITY:   Version : " FK_ID_VERSION));
  Serial.println(F("IDENTITY:   " FK_ID_BOARD));
  Serial.println(F("IDENTITY:   " FK_ID_SOURCE));
  Serial.println(F("IDENTITY:   " FK_ID_FORK));
  Serial.println(F("IDENTITY:   Built   : " __DATE__ " " __TIME__));
  Serial.println(F("IDENTITY:   " FK_ID_AUTHOR));
  Serial.println(F("IDENTITY:   " FK_ID_BILI));
  Serial.println(F("IDENTITY:   " FK_ID_OSH));
  Serial.println(F("IDENTITY:   " FK_ID_TAOBAO));
  Serial.println(F("IDENTITY:   " FK_ID_GITHUB));
  Serial.println(F("IDENTITY: ============================================"));
}

/**
 * @brief 复位原因中文名（启动日志与 CLI 的 sys 命令共用）
 * @param reason esp_reset_reason() 的返回值（用 uint8_t 传递，避免头文件依赖 esp_system.h）
 */
const char* resetReasonName(uint8_t reason) {
  switch ((esp_reset_reason_t)reason) {
    case ESP_RST_POWERON: return "上电复位";
    case ESP_RST_EXT: return "外部复位";
    case ESP_RST_SW: return "软件复位";
    case ESP_RST_PANIC: return "异常复位（崩溃）";
    case ESP_RST_INT_WDT: return "中断看门狗（关中断过久）";
    case ESP_RST_TASK_WDT: return "任务看门狗（任务卡死）";
    case ESP_RST_WDT: return "看门狗";
    case ESP_RST_DEEPSLEEP: return "深睡唤醒";
    case ESP_RST_BROWNOUT: return "欠压复位";
    default: return "未知";
  }
}

/**
 * @brief 启动阶段标记：每步打印并 flush。
 *
 * USB-CDC 在复位瞬间会丢掉还没发完的数据，导致"卡在哪一步"看不出来。
 * flush 保证每个标记都真正送到主机，这样即使之后立刻复位，也能看到最后一条。
 */
static void bootMark(const char *what) {
  Serial.printf("[boot] %s\n", what);
  Serial.flush();
}

void setup() {
  // 【欠压复位(brownout)】：flix power.ino 里是“一上电就关掉”，理由是电机浪涌会误触发。
  // 但那会让芯片在 3V3 掉到门限以下时继续跑——RAM 保持不住，堆管理器的空闲链表会被写成
  // 随机值，最后表现为莫名其妙的位置（本次现场就是 StoreProhibited，EXCVADDR=0x979b065c，
  // 崩溃栈落在 tlsf_malloc）；同一时刻板载 IMU / 气压计因为掉压而“失联”，MISO 被拉低、
  // 所有寄存器读成 0x00。这种“半死”状态比一次干净的重启危险得多。
  // 所以默认改为【使能】：宁可欠压时干净复位一次（st 里能看到“欠压复位”），
  // 也不要在掉压下继续算姿态。真的因电机浪涌误复位，再把 kBrownoutResetEnabled 置 0。
#if kBrownoutResetEnabled
  REG_SET_BIT(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_ENA);
  REG_SET_BIT(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_RST_ENA);
#else
  REG_CLR_BIT(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_ENA);
#endif

  Serial.begin(115200);
  delay(200);
  Serial.println("Boot...");
  printIdentity();   // 开机第一屏：版本与品牌横幅（指纹校验用）

  Serial.printf("[boot] 欠压复位(BROWN_OUT)：%s\n",
                kBrownoutResetEnabled ? "已使能（掉到门限以下会干净复位，不会半死）"
                                      : "已禁用（config.h: kBrownoutResetEnabled=0）");

  // 芯片信息 + 上次复位原因：确认目标板型、判断是看门狗/欠压/崩溃
  Serial.printf("[boot] 芯片 %s  核心 %u  主频 %u MHz  Flash %u MB  复位原因：%s\n",
                ESP.getChipModel(), (unsigned)ESP.getChipCores(),
                (unsigned)ESP.getCpuFreqMHz(),
                (unsigned)(ESP.getFlashChipSize() / (1024UL * 1024UL)),
                resetReasonName((uint8_t)esp_reset_reason()));
  Serial.flush();

  // 板型提示：S3 板型跑在经典 ESP32 上时，GPIO6/8/9/11 是 Flash 脚，必须提醒
#if defined(CONFIG_IDF_TARGET_ESP32) && \
    (defined(PCB_YaoKun_LCKFB_ESP32S3) || defined(PCB_YaoKun_S3mini) || \
     defined(PCB_YaoKun_S3mini_B) || defined(PCB_YaoKun_S3mini_A))
  Serial.println("[boot] 注意：当前芯片是经典 ESP32，但 config.h 选的是 ESP32-S3 板型；");
  Serial.println("[boot]       已跳过 Flash/不存在引脚，建议改用 #define PCB_HLG_V2");
#endif
#if defined(PCB_HLG_V2)
  Serial.println("[boot] 板型：PCB_HLG_V2（火龙果 HLG 2.0，引脚按厂家 V1.3 实测定义）");
  Serial.printf("[boot]       IMU: SPI 座 18/19/23/5（本板 9250 插这里）或 I2C 排母 21/22\n");
  Serial.printf("[boot]       电机 32/33/27/26  单灯 GPIO2  电压 35  蜂鸣器 25  激光 16/17\n");
  Serial.printf("[boot]       光流 SPI 12/13/14/15（GPIO12=MTDI 捆扎脚，见 Docs/eFuse 方案）\n");
#elif defined(PCB_YaoKun_ESP32Dev)
  Serial.println("[boot] 板型：PCB_YaoKun_ESP32Dev（经典 ESP32 模板，引脚待按实际接线确认）");
#endif

  // LED 初始化（红绿蓝）
  g_led_mode = LED_BOOT;
  ledInit();          // 内部含引脚合法性判断与蓝灯初始化（引脚无效时整体跳过，绝不越界访问）
  bootMark("led ok");

  // 蜂鸣器初始化并播放上电提示音
  buzzerInit();
  buzzerPlay(BUZ_POWER_ON);
  bootMark("buzzer ok");

  // 电机初始化（硬件层）
  const bool motor_ok = motorInit();
  motorsWriteAll(0,0,0,0);
  if (!motor_ok) {
    Serial.println("LEDC motor init FAILED");
    g_motor_fault = true;
    disarmNow(FS_MOTOR_FAIL);
    g_led_mode = LED_FAILSAFE;
    setStatusMsg("FAILSAFE: MOTOR_FAIL (LEDC init)");
  }
  bootMark("motor ok");

  // IMU 自动检测与初始化
  bootMark("imu begin");
  if (!g_imu.begin()) {
    Serial.println("IMU init FAILED (no sensor detected)");
    setStatusMsg("IMU FAIL: SAFE MODE");
    g_imu_ok = false;
    // 不再死循环：进入安全模式（串口/网页/CLI 仍可用），并自动扫 I2C 方便排查接线
    i2cScanPrint();
  } else {
    g_imu_ok = true;
    bootMark("gyro calibrating");
    Serial.println("Calibrating gyro... keep still");
    g_imu.calibrateGyro(500, 2);
    Serial.println("Gyro calibration done");
    // 校准后立刻读一帧并打印：这一行是判断「IMU 到底给不给数据」最省事的证据。
    //   · 加速度模长应 ≈ 1.000（不是 0、也不是 2 或 0.5）
    //   · 角速度静态应 < 1 °/s（若仍有几度/秒，说明零偏没扣掉 → 校准期间读到的是 0）
    ImuSample sc;
    if (g_imu.read(&sc)) {
      const float an = sqrtf(sc.ax_g * sc.ax_g + sc.ay_g * sc.ay_g + sc.az_g * sc.az_g);
      Serial.printf("[imu] 校准后首帧：a=%+.3f %+.3f %+.3f g（模长 %.3f） g=%+.2f %+.2f %+.2f °/s\n",
                    sc.ax_g, sc.ay_g, sc.az_g, an, sc.gx_dps, sc.gy_dps, sc.gz_dps);
      if (an < 0.3f) {
        Serial.println(F("[imu] ⚠ 加速度模长接近 0：滤波器没有重力参考，姿态会一直漂；请执行 imu raw 看寄存器"));
      }
    } else {
      Serial.println(F("[imu] ⚠ 校准后首帧读取失败：SPI 读取异常，请执行 imu raw / imu reset"));
    }
    bootMark("gyro done");
  }

  // 姿态滤波器初始化
  g_ahrs_madgwick.begin(kMadgwickBeta);
  g_ahrs_mahony.begin(kMahonyKp, kMahonyKi);
  g_ahrs_mahony.setIntegralLimitRads(kMahonyIntegralLimitRads);
  g_ahrs_mahony.setSpinRateLimitDps(kMahonySpinLimitDps);
  bootMark("ahrs ok");

  // 加载并应用 PID 参数
  bootMark("load params");
  loadTunings();
  applyTunings(g_tunings);
  resetAllPid();
  bootMark("params ok");

  // 调试模式（禁用锁定）是从 NVS 读出来的，忘了关就会一直生效，开机必须显式提醒
  if (g_config.debug_mode) {
    Serial.println(F("[boot] ⚠ 调试模式：开启（禁用锁定）——跳过解锁检查与自动安全上锁"));
    Serial.println(F("[boot]    台架调试请务必拆桨；飞行前执行 debug off 恢复正常锁定"));
  }

  // ---------------------------------------------------------------------
  // 新板扩展硬件（创新点整合）：
  //   1) MS5611 / QMC5883L / VL53L1X / PMW3901 传感器（未接/未装库会自动降级）
  //   2) ELRS CRSF 实体遥控接收机（与网页遥控按优先级仲裁）
  // ---------------------------------------------------------------------
  bootMark("sensors");
  sensorsBegin();
  bootMark("rc_ext");
  rcExtBegin();

  // 配置电池电压 ADC
  if (kVbattAdcPin >= 0 && pinExists(kVbattAdcPin)) {
#if defined(ARDUINO_ARCH_ESP32)
    analogReadResolution(12);
    analogSetPinAttenuation(kVbattAdcPin, ADC_11db);
#endif
  }
  bootMark("adc ok");

  // 电池电压自检：欠压是"IMU 跑一会儿就掉线 + 莫名崩溃"的头号嫌疑，
  // 开机就把实测值打出来，低于 kLowBattWarnV 直接给结论。
  {
    const float vb = readVbatt();
    if (isnan(vb)) {
      Serial.println(F("[boot] 电池：读取失败（ADC 引脚不可用）"));
    } else {
      Serial.printf("[boot] 电池：%.2f V", vb);
      if (vb < kLowBattWarnV) {
        Serial.printf("  ⚠ 偏低（< %.2f V）：WiFi 发射与电机浪涌可能把 3V3 拉进欠压窗口，\n",
                      (double)kLowBattWarnV);
        Serial.println(F("[boot]       典型症状＝开机正常、连上网页一会儿后 IMU 掉线（寄存器全 0x00）、甚至莫名崩溃"));
        Serial.println(F("[boot]       处理：换满电电池（≥3.8 V）或改用 USB 供电再试"));
      }
      Serial.println();
    }
  }

  // 初始状态为上锁（无故障）
  bootMark("disarm");
  disarmNow(FS_NONE);

  // 启动 WiFi 热点和 Web 服务器
  bootMark("wifi");
  wifiStartAp();
  webServerStart();
  bootMark("web ok");

  // ESP-NOW 端点：必须在 WiFi 起来之后初始化（AP 模式同样可用，信道跟随热点）。
  // 失败不影响飞控与网页，只是这一路链路不可用。
  espnow_link::begin();
  bootMark("espnow ok");

  // 系统就绪提示音
  buzzerPlay(BUZ_READY);
  g_led_mode = LED_DISARMED;
  Serial.println("Ready. Open http://192.168.4.1/");

  // 串口命令行：放在初始化日志之后，提示符是开机最后一屏
  cliInit();
  bootMark("setup done");
}

void loop() {
  static uint32_t last_us = 0, next_us = 0;

  // 更新 LED 状态（红绿灯）
  ledUpdate();

  // 更新蜂鸣器状态机
  buzzerUpdate();

  // 外部实体遥控解析（ELRS CRSF）+ 新板传感器轮询。
  // 两者都是非阻塞实现：解析逐字节推进、传感器按限频轮询，不会拖慢 500 Hz 控制循环。
  rcExtUpdate();
  sensorsUpdate();

  // 串口命令行（非阻塞，每次最多 32 字节）
  cliUpdate();

  // ESP-NOW 链路：把 WiFi 任务里排队的帧取出来校验、派发、回执。
  // 非阻塞（队列空时一次 xQueueReceive 就返回），不会拖慢 500 Hz 控制循环。
  espnow_link::update();

  // 阻塞操作（NVS 保存、陀螺仪校准等）之后重同步控制时基，
  // 避免下一次 dt 过大被误判为 DT_LIMIT 故障。放在取时戳之前，本周期即可生效。
  if (g_loop_timing_reset) {
    g_loop_timing_reset = false;
    last_us = 0;
  }

  const uint32_t now_us = micros();
  if (last_us == 0) { last_us = now_us; next_us = now_us + kLoopPeriodUs; return; }
  if ((int32_t)(now_us - next_us) >= 0) {
    while ((int32_t)(now_us - next_us) >= 0) next_us += kLoopPeriodUs;
    const float dt = (now_us - last_us) * 1e-6f;
    last_us = now_us;

    // 核心控制循环（IMU 初始化失败时进入安全模式：不跑控制，串口/网页/传感器调试仍可用）
    if (g_imu_ok) controlStep(dt);

    // 安全兜底：未解锁（且没有正在进行的电机测试）时，每一圈都把四路电机强制压到 0。
    // 目的：万一 controlStep 因为 IMU 故障、校准阻塞、故障分支提前 return 而没有执行，
    // 电机占空比也不会停在「上一次的值」上——上锁状态就该绝对没有输出。
    if (!g_armed) {
      MotorTestState mt_chk;
      if (!getMotorTestState(&mt_chk)) motorsWriteAll(0.0f, 0.0f, 0.0f, 0.0f);
      // IMU 自恢复：本板 IMU 走 SPI 排母，供电掉压就会"半死"——读数卡住不变，
      // 或寄存器突然全读 0x00（imu raw 里 WHO_AM_I=0x00）。
      // 上锁状态下每 5 秒重试一次初始化，电源恢复/接触改善后能自动接回来；
      // 飞行中绝不重试，避免校准阻塞打断控制。
      static uint32_t last_imu_retry_ms = 0;
      const uint32_t now_ms_imu = millis();
      const bool imu_stale = (g_imu_last_ok_ms != 0) && ((now_ms_imu - g_imu_last_ok_ms) > 2000);
      if (!g_armed && (imu_stale || !g_imu_ok) && (now_ms_imu - last_imu_retry_ms) > 5000) {
        last_imu_retry_ms = now_ms_imu;
        Serial.println(F("[imu] 数据已停止更新（或初始化失败），尝试自动重新初始化…"));
        if (imuReinit()) g_imu_ok = true;
      }
    }

    // 电压告警检查（每200ms）
    static uint32_t last_voltage_check_ms = 0;
    uint32_t now_ms = millis();
    if (now_ms - last_voltage_check_ms >= 200) {
      last_voltage_check_ms = now_ms;
      updateVoltageAlert();
    }

    // 蓝色 LED 状态更新（慢闪/常亮/快闪）
    static uint32_t last_blue_update = 0;
    if (now_ms - last_blue_update >= 50) {
      last_blue_update = now_ms;
      RcCommand rc = getRcCommand();
      bool flying = g_armed && (rc.throttle > 0.05f);
      bool led_on = false;
      if (flying) {
        led_on = (now_ms % 200) < 100;          // 快闪（周期200ms）
      } else if (g_websocket_connected) {
        led_on = true;                          // 常亮（网页连接）
      } else {
        led_on = (now_ms % 1000) < 500;         // 慢闪（待机）
      }
      setBlueLed(led_on);   // 统一走合成层（单灯板型叠加到同一颗灯上）
    }

    // 电压告警 LED 覆盖（优先级高于飞控状态）
    applyVoltageLed();

  } else {
    delayMicroseconds(50);
  }
}