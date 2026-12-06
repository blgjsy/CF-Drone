/**
 * @file storage.ino
 * @brief 参数存储模块（NVS 非易失性存储）,20260612
 * 
 * 本文件包含飞控所有可调节参数的 NVS 存储实现。
 * 包括 PID 参数、运行时配置（最大角度、超时等）、水平校准偏置、滤波器模式等。
 * 这些参数在 setup() 中加载，在 Web 调参时保存。
 */

#include "drone_types.h"
#include "config.h"
#include <Preferences.h>

// ============================================================
// 参数存储全局变量（定义）
// ============================================================

// 默认运行时配置（preset 命令恢复的就是这组值）
static const RuntimeConfig kDefaultConfig = {
  kDefaultMaxAngleDeg, kDefaultMaxYawRateDps, kDefaultTiltDisarmDeg,
  kDefaultCmdTimeoutMs, kDefaultTelemPeriodMs,
  kDefaultTorqueScaleMin, kDefaultTorqueScaleSlope,
  kRcPriorityExtFirst,   // 默认：实体遥控优先
  0,                     // 默认：关闭调试模式（0=正常锁定，1=禁用锁定）
};

// 默认 PID 调参组
// 角速率环默认值对齐厂家 v1.2（2026-11-10 折中值）：0.025/0.0002 → 0.010/0.00008。
// 【为什么下调】原来那组是给更轻/更高 KV 的样机配的，换到 HLG 2.0 机架（桨更大、
// 电机响应更慢）后等效增益偏高，表现为小幅高频抖动；下调后仍留 3 倍余量，
// 需要更硬的手感可用 `pid rate <P> <I> <D>` 现场加回去并保存。
static const Tunings kDefaultTunings = {
  {2.0f, 0.001f, 0.0f},       // 角度环 PID
  {0.010f, 0.0f, 0.00008f},   // 角速率环 PID
  // 偏航角速率 PID：Ki 从 0 改为 0.005（2026-10-23 实测修复"匀速自旋"）。
  // 【为什么必须有 Ki】yaw 是单层角速率环（横滚/俯仰有外层角度环兜底，yaw 没有），
  // Ki=0 时电机/桨的扭矩不对称没有手段消除——P 控制器只能"靠残余转速换反扭矩"，
  // 表现就是飞机匀速自旋（地效下不对称被放大，近地面更明显）。
  // 【量级依据】yaw 输出限幅 ±0.3（归一化扭矩）；取 Ki=0.005，在 20°/s 残余误差下
  // 约 1 秒即可积出 0.1 量级的反扭矩吃掉不对称；Pid 类自带抗饱和（限幅时积分×0.99），不会积爆。
  {0.030f, 0.005f, 0.0f},
};

// 运行时配置（从网页/串口可调节的参数）
RuntimeConfig g_config = kDefaultConfig;

// PID 调参组
Tunings g_tunings = kDefaultTunings;

// 水平校准偏置
float g_level_roll_offset_deg = 0.0f;
float g_level_pitch_offset_deg = 0.0f;
float g_level_yaw_offset_deg = 0.0f;

// PID 参数脏标志及互斥锁
volatile bool g_tunings_dirty = false;
portMUX_TYPE g_cfgMux = portMUX_INITIALIZER_UNLOCKED;

// 当前姿态滤波器模式（0: Madgwick, 1: Mahony, 2: 互补滤波）
FilterMode g_filter_mode = kFilterMode;

// NVS 偏好设置对象
Preferences g_prefs;

// ============================================================
// 辅助函数：对运行时配置进行限幅（内部使用，static）
// ============================================================
static void clampConfig(RuntimeConfig *cfg) {
  cfg->max_angle_deg = clampf(cfg->max_angle_deg, kMinMaxAngleDeg, kMaxMaxAngleDeg);
  cfg->max_yaw_rate_dps = clampf(cfg->max_yaw_rate_dps, kMinMaxYawRateDps, kMaxMaxYawRateDps);
  cfg->tilt_disarm_deg = clampf(cfg->tilt_disarm_deg, kMinTiltDisarmDeg, kMaxTiltDisarmDeg);
  cfg->cmd_timeout_ms = clampu32(cfg->cmd_timeout_ms, kMinCmdTimeoutMs, kMaxCmdTimeoutMs);
  cfg->telem_period_ms = clampu32(cfg->telem_period_ms, kMinTelemPeriodMs, kMaxTelemPeriodMs);
  cfg->torque_scale_min = clampf(cfg->torque_scale_min, kMinTorqueScaleMin, kMaxTorqueScaleMin);
  cfg->torque_scale_slope = clampf(cfg->torque_scale_slope, kMinTorqueScaleSlope, kMaxTorqueScaleSlope);
  if (cfg->rc_priority > kRcPriorityWebFirst) cfg->rc_priority = kRcPriorityExtFirst;
  cfg->debug_mode = (cfg->debug_mode != 0) ? 1 : 0;   // 只有 0/1 两种取值
}

// ============================================================
// 从 NVS 加载所有参数
// ============================================================
void loadTunings() {
  g_prefs.begin("drone", true);   // 只读模式打开命名空间 "drone"

  // PID 参数
  g_tunings.angle.kp = g_prefs.getFloat("a_kp", g_tunings.angle.kp);
  g_tunings.angle.ki = g_prefs.getFloat("a_ki", g_tunings.angle.ki);
  g_tunings.angle.kd = g_prefs.getFloat("a_kd", g_tunings.angle.kd);
  g_tunings.rate.kp = g_prefs.getFloat("r_kp", g_tunings.rate.kp);
  g_tunings.rate.ki = g_prefs.getFloat("r_ki", g_tunings.rate.ki);
  g_tunings.rate.kd = g_prefs.getFloat("r_kd", g_tunings.rate.kd);
  g_tunings.yaw.kp = g_prefs.getFloat("y_kp", g_tunings.yaw.kp);
  g_tunings.yaw.ki = g_prefs.getFloat("y_ki", g_tunings.yaw.ki);
  g_tunings.yaw.kd = g_prefs.getFloat("y_kd", g_tunings.yaw.kd);

  // 运行时配置
  g_config.max_angle_deg = g_prefs.getFloat("max_ang", g_config.max_angle_deg);
  g_config.max_yaw_rate_dps = g_prefs.getFloat("max_yaw", g_config.max_yaw_rate_dps);
  g_config.tilt_disarm_deg = g_prefs.getFloat("tilt_dis", g_config.tilt_disarm_deg);
  g_config.cmd_timeout_ms = g_prefs.getUInt("cmd_to", g_config.cmd_timeout_ms);
  g_config.telem_period_ms = g_prefs.getUInt("telem_ms", g_config.telem_period_ms);
  g_config.torque_scale_min = g_prefs.getFloat("tq_min", g_config.torque_scale_min);
  g_config.torque_scale_slope = g_prefs.getFloat("tq_slope", g_config.torque_scale_slope);
  g_config.rc_priority = g_prefs.getUChar("rc_prio", g_config.rc_priority);
  g_config.debug_mode = g_prefs.getUChar("debug", g_config.debug_mode);   // 调试模式：默认持久化
  clampConfig(&g_config);

  // 水平校准偏置
  g_level_roll_offset_deg = g_prefs.getFloat("lvl_roll", g_level_roll_offset_deg);
  g_level_pitch_offset_deg = g_prefs.getFloat("lvl_pitch", g_level_pitch_offset_deg);
  g_level_yaw_offset_deg = g_prefs.getFloat("lvl_yaw", g_level_yaw_offset_deg);

  // 滤波器模式
  const uint32_t imu_filt = g_prefs.getUInt("imu_filt", (uint32_t)g_filter_mode);
  if (imu_filt <= (uint32_t)FILTER_COMP) {
    g_filter_mode = (FilterMode)imu_filt;
  }

  // 蜂鸣器设置（注意：这些函数在 hardware.ino 中实现）
  bool mute = g_prefs.getBool("buz_mute", false);
  setBuzzerMute(mute);
  uint8_t repeat = g_prefs.getUChar("to_repeat", 3);
  setTakeoffRepeat(repeat);

  // 定高增益（运行时可调，默认值来自 config.h）
  g_ah_kp = g_prefs.getFloat("ah_kp", g_ah_kp);
  g_ah_ki = g_prefs.getFloat("ah_ki", g_ah_ki);
  g_ah_kd = g_prefs.getFloat("ah_kd", g_ah_kd);
  g_ah_max_corr = g_prefs.getFloat("ah_max", g_ah_max_corr);
  g_ah_kp = clampf(g_ah_kp, 0.0f, 5.0f);
  g_ah_ki = clampf(g_ah_ki, 0.0f, 2.0f);
  g_ah_kd = clampf(g_ah_kd, 0.0f, 5.0f);
  g_ah_max_corr = clampf(g_ah_max_corr, 0.0f, 1.0f);

  g_prefs.end();
}

// ============================================================
// 保存所有参数到 NVS
// ============================================================
void saveTunings() {
  g_prefs.begin("drone", false);  // 读写模式打开命名空间 "drone"

  // PID 参数
  g_prefs.putFloat("a_kp", g_tunings.angle.kp);
  g_prefs.putFloat("a_ki", g_tunings.angle.ki);
  g_prefs.putFloat("a_kd", g_tunings.angle.kd);
  g_prefs.putFloat("r_kp", g_tunings.rate.kp);
  g_prefs.putFloat("r_ki", g_tunings.rate.ki);
  g_prefs.putFloat("r_kd", g_tunings.rate.kd);
  g_prefs.putFloat("y_kp", g_tunings.yaw.kp);
  g_prefs.putFloat("y_ki", g_tunings.yaw.ki);
  g_prefs.putFloat("y_kd", g_tunings.yaw.kd);

  // 运行时配置
  g_prefs.putFloat("max_ang", g_config.max_angle_deg);
  g_prefs.putFloat("max_yaw", g_config.max_yaw_rate_dps);
  g_prefs.putFloat("tilt_dis", g_config.tilt_disarm_deg);
  g_prefs.putUInt("cmd_to", g_config.cmd_timeout_ms);
  g_prefs.putUInt("telem_ms", g_config.telem_period_ms);
  g_prefs.putFloat("tq_min", g_config.torque_scale_min);
  g_prefs.putFloat("tq_slope", g_config.torque_scale_slope);
  g_prefs.putUChar("rc_prio", g_config.rc_priority);
  g_prefs.putUChar("debug", g_config.debug_mode);   // 调试模式：切一次就落盘，重启后仍生效

  // 水平校准偏置
  g_prefs.putFloat("lvl_roll", g_level_roll_offset_deg);
  g_prefs.putFloat("lvl_pitch", g_level_pitch_offset_deg);
  g_prefs.putFloat("lvl_yaw", g_level_yaw_offset_deg);

  // 滤波器模式
  g_prefs.putUInt("imu_filt", (uint32_t)g_filter_mode);

  // 蜂鸣器设置
  g_prefs.putBool("buz_mute", isBuzzerMuted());
  g_prefs.putUChar("to_repeat", getTakeoffRepeat());

  // 定高增益
  g_prefs.putFloat("ah_kp", g_ah_kp);
  g_prefs.putFloat("ah_ki", g_ah_ki);
  g_prefs.putFloat("ah_kd", g_ah_kd);
  g_prefs.putFloat("ah_max", g_ah_max_corr);

  g_prefs.end();
}

/**
 * @brief 参数恢复默认值并保存（串口 CLI 的 preset 命令，需上锁）
 *
 * 恢复范围：运行时配置、PID、定高增益、滤波器模式。
 * 水平校准偏置与蜂鸣器设置保持不变（那是装机/硬件相关，不该被一键清掉）。
 */
void resetParametersToDefaults() {
  portENTER_CRITICAL(&g_cfgMux);
  g_config = kDefaultConfig;
  g_tunings = kDefaultTunings;
  g_tunings_dirty = true;
  g_ah_kp = kAhKp;
  g_ah_ki = kAhKi;
  g_ah_kd = kAhKd;
  g_ah_max_corr = kAhMaxCorr;
  g_filter_mode = kFilterMode;
  portEXIT_CRITICAL(&g_cfgMux);

  saveTunings();          // NVS 写入放在临界区外
  setStatusMsg("PRESET");
}