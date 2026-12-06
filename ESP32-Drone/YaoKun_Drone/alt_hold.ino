/**
 * @file alt_hold.ino
 * @brief 气压/激光定高（从 flix 移植的创新点，并结合新板 MS5611 / VL53L1X）
 *
 * 控制结构：
 *   高度误差 → 油门修正（PD + 慢积分），并叠加高度变化率阻尼。
 *   高度源：低空（< kAhTofMaxM）优先用激光测距（精度 cm 级），
 *           高空或没有激光时用 MS5611 气压高度（低通后）。
 *
 * 安全设计：
 *   - 仅允许在「已解锁且已在空中」时启用（防止地面误触直接推油门起飞）
 *   - 未解锁 / 高度源丢失 / 油门杆大幅移动 → 自动退出
 *   - 输出限幅、积分限幅、最小油门保护
 *   - 退出后立即回落到手动油门，不会出现「油门跳变」
 *
 * @brief 淘宝店: 耀坤智联 https://shop35432590.taobao.com/
 * @brief 哔哩哔哩B站：耀坤智联 ；
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 */

#include "drone_types.h"
#include "config.h"

// ============================================================================
// 定高增益（运行时可调：串口 CLI `set AH_KP 0.8` / 网页 CFG，save 后写入 NVS）
// ============================================================================
float g_ah_kp = kAhKp;               // 高度误差(米) → 油门修正
float g_ah_ki = kAhKi;               // 高度误差积分
float g_ah_kd = kAhKd;               // 垂直速度(米/秒) → 阻尼
float g_ah_max_corr = kAhMaxCorr;    // 油门修正限幅

// ============================================================================
// 定高内部状态
// ============================================================================
static bool  s_ah_request = false;   // 用户请求（Web 开关）
static bool  s_ah_engaged = false;   // 是否已真正生效
static float s_ah_target_m = 0.0f;   // 目标高度
static float s_ah_stick_ref = 0.0f;  // 启用时的油门杆位置（用于判断抢杆退出）
static float s_ah_base_thr = 0.0f;   // 基准油门（悬停油门估计）
static float s_ah_integral = 0.0f;   // 高度误差积分
static float s_ah_out = 0.0f;        // 当前输出油门
static float s_ah_alt_rate = 0.0f;   // 高度变化率（m/s，低通）
static float s_ah_last_alt = NAN;
static uint32_t s_ah_last_alt_ms = 0;

// ============================================================================
// 内部辅助
// ============================================================================

/** 是否有可用高度源 */
bool altHoldSensorOk() {
  const bool baro_ok = g_sensors.baro_ok && isFinitef(g_sensors.baro_alt_m);
  const bool tof_ok = g_sensors.tof_ok && (g_sensors.tof_m > 0.03f);
  return baro_ok || tof_ok;
}

/** 当前用于控制的高度（米）：低空优先激光，否则气压 */
static float ahAltitude() {
  if (g_sensors.tof_ok && g_sensors.tof_m > 0.03f && g_sensors.tof_m < kAhTofMaxM) {
    return g_sensors.tof_m;
  }
  if (g_sensors.baro_ok && isFinitef(g_sensors.baro_alt_m)) {
    return g_sensors.baro_alt_m;
  }
  return NAN;
}

/** 退出定高（why 为空则不提示） */
static void ahDisengage(const char *why) {
  if (!s_ah_engaged) {
    s_ah_request = false;
    return;
  }
  s_ah_engaged = false;
  s_ah_request = false;
  s_ah_integral = 0.0f;
  s_ah_out = 0.0f;
  s_ah_alt_rate = 0.0f;
  s_ah_last_alt = NAN;
  s_ah_last_alt_ms = 0;
  if (why != nullptr) setStatusMsg(why);
  buzzerPlay(BUZ_SHORT_BEEP);
}

// ============================================================================
// 对外接口
// ============================================================================

bool altHoldEngaged() { return s_ah_engaged; }

float altHoldThrottle() { return s_ah_out; }

/** 静默复位（上锁时调用，不提示、不蜂鸣） */
void altHoldReset() {
  s_ah_engaged = false;
  s_ah_request = false;
  s_ah_integral = 0.0f;
  s_ah_out = 0.0f;
  s_ah_alt_rate = 0.0f;
  s_ah_last_alt = NAN;
  s_ah_last_alt_ms = 0;
}

/**
 * @brief 请求开启/关闭定高（来自 Web 按钮）
 * @return true 表示请求已受理（真正生效在下个控制周期）；false 表示条件不满足
 */
bool altHoldRequest(bool on) {
  if (!on) {
    // 只清请求，由控制循环在下个周期安全退出（避免 Web 任务与控制循环并发改状态）
    s_ah_request = false;
    return true;
  }
  if (!g_armed) {
    setStatusMsg("AH: ARM FIRST");
    buzzerPlay(BUZ_FAST_ALARM);
    return false;
  }
  if (!altHoldSensorOk()) {
    setStatusMsg("AH: NO SENSOR");
    buzzerPlay(BUZ_FAST_ALARM);
    return false;
  }
  s_ah_request = true;
  return true;
}

/**
 * @brief 定高控制更新（每个控制周期调用一次）
 * @param dt 控制周期（秒）
 * @param rc 当前遥控指令（用于油门杆退出判断与基准油门）
 *
 * 注意：无论是否处于定高，都应调用本函数——它负责处理「请求 → 生效」的状态迁移。
 */
void altHoldUpdate(float dt, const RcCommand &rc) {
  // 未请求：确保已退出
  if (!s_ah_request) {
    if (s_ah_engaged) ahDisengage("AH: OFF");
    return;
  }
  // 未解锁：立即退出
  if (!g_armed) {
    ahDisengage(nullptr);
    return;
  }
  if (!(dt > 0.0f)) return;
  if (!altHoldSensorOk()) {
    ahDisengage("AH: SENSOR LOST");
    return;
  }

  const float alt = ahAltitude();
  if (!isFinitef(alt)) {
    ahDisengage("AH: NO ALT");
    return;
  }

  // ---- 首次启用：锁定目标高度与基准油门 ----
  if (!s_ah_engaged) {
    const bool in_air = (rc.throttle > 0.10f) || (alt > 0.30f);
    if (!in_air) {
      // 地面上不允许启用（否则会直接把飞机推起来）
      setStatusMsg("AH: TAKEOFF FIRST");
      buzzerPlay(BUZ_FAST_ALARM);
      s_ah_request = false;
      return;
    }
    s_ah_target_m = alt;
    s_ah_stick_ref = clampf(rc.throttle, 0.0f, 1.0f);
    float base = s_ah_stick_ref;
    if (base < kAhMinThrottle * 2.0f) base = kAhBaseThrottle;  // 留空/特技时用默认悬停油门
    s_ah_base_thr = base;
    s_ah_integral = 0.0f;
    s_ah_alt_rate = 0.0f;
    s_ah_last_alt = alt;
    s_ah_last_alt_ms = millis();
    s_ah_out = clampf(base, kAhMinThrottle, 1.0f);
    s_ah_engaged = true;
    setStatusMsg("AH: ON");
    buzzerPlay(BUZ_DOUBLE_BEEP);
  }

  // ---- 抢杆退出：油门杆相对启用位置偏移过大 ----
  if (fabsf(rc.throttle - s_ah_stick_ref) > kAhExitThrottle) {
    ahDisengage("AH: STICK");
    return;
  }

  // ---- 高度变化率：只在高度源更新时按真实间隔计算，避免用控制周期 dt 造成微分尖峰 ----
  if (isFinitef(s_ah_last_alt) && (alt != s_ah_last_alt)) {
    if (s_ah_last_alt_ms != 0) {
      const float dT = (millis() - s_ah_last_alt_ms) * 0.001f;
      if (dT > 0.005f) {
        const float rate_now = (alt - s_ah_last_alt) / dT;
        s_ah_alt_rate += 0.3f * (rate_now - s_ah_alt_rate);  // 一阶低通
      }
    }
    s_ah_last_alt = alt;
    s_ah_last_alt_ms = millis();
  }

  // ---- 高度闭环 ----
  float err = s_ah_target_m - alt;
  if (fabsf(err) < kAhDeadbandM) err = 0.0f;        // 死区，避免小幅抖动
  s_ah_integral = clampf(s_ah_integral + err * dt, -kAhIntegralLimit, kAhIntegralLimit);

  float corr = g_ah_kp * err + g_ah_ki * s_ah_integral - g_ah_kd * s_ah_alt_rate;
  corr = clampf(corr, -g_ah_max_corr, g_ah_max_corr);

  s_ah_out = clampf(s_ah_base_thr + corr, kAhMinThrottle, 1.0f);
}
