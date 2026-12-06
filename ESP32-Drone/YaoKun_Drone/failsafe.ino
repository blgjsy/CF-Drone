/**
 * @file failsafe.ino  
 * @brief 故障保护与解锁状态机（解锁/上锁、紧急停止、故障处理）20260612
 * 
 * @brief 淘宝店: 耀坤智联（提供本项目所需电子元器件套件，基础元件仅需9.9元） ； 
 * @brief 哔哩哔哩B站：耀坤智联 ； 
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）

 * 本文件包含飞控的安全核心逻辑：
 *   - 解锁条件判断 (canArm)
 *   - 解锁状态机 (updateArmingState)
 *   - 上锁/紧急停止 (disarmNow, requestKill)
 * 
 * 这些函数被主控制循环 controlStep() 调用。
 */

#include "drone_types.h"
#include "config.h"
#include "drone_led.h"
#include "drone_buzzer.h"
#include "drone_pid.h"

// ============================================================
// 故障保护相关全局变量定义
// ============================================================
bool g_armed = false;
bool g_arm_inhibit = false;    // 解锁禁止（故障后）
uint32_t g_arm_hold_start_ms = 0;  // 解锁保持开始时间
bool g_arm_latch = false;      // 解锁保持锁（CLI / 网页 / 内八手势解锁后背书，开关回低位不立即上锁）
volatile uint8_t g_web_arm_cmd = 0;  // 网页 ARM 按钮请求（0=无 1=解锁 2=上锁），由控制循环处理

uint8_t g_last_fs = FS_NONE;   // 最后一次故障原因
volatile bool g_kill_pending = false;      // 紧急停止请求标志
volatile uint8_t g_kill_reason = FS_KILL;  // 紧急停止原因
portMUX_TYPE g_killMux = portMUX_INITIALIZER_UNLOCKED;

// ============================================================
// 故障保护函数实现
// ============================================================

/**
 * @brief 请求紧急停止（触发故障保护）
 * @param reason 故障原因（FailSafeReason）
 */
void requestKill(uint8_t reason) {
  portENTER_CRITICAL(&g_killMux);
  g_kill_pending = true;
  g_kill_reason = reason;
  portEXIT_CRITICAL(&g_killMux);
}

/**
 * @brief 立即上锁（停止电机，进入故障保护状态）
 * @param reason 故障原因
 */
void disarmNow(uint8_t reason) {
  // ---------- 调试模式（禁用锁定）：忽略「自动安全上锁」，只保留手动/急停/开机初始化 ----------
  // 只屏蔽会打断台架调试的原因：遥控超时、网页断开、IMU 失效、倾角超限、控制周期超限。
  // FS_MANUAL（开关拨低/CLI disarm）、FS_KILL（急停）、FS_NONE（开机初始化）、
  // FS_MOTOR_FAIL（电机输出失效，此时占空比会卡在最后一个值，必须真上锁）照常执行。
  if (g_config.debug_mode) {
    switch (reason) {
      case FS_CMD_TIMEOUT:
      case FS_WS_DISCONNECT:
      case FS_IMU_FAIL:
      case FS_TILT_LIMIT:
      case FS_DT_LIMIT: {
        // 静默忽略：这里一秒会命中几十次，任何打印都会把串口刷满
        // （以前这里有一条限流打印，实测仍然刷屏，已去掉）。
        return;
      }
      default:
        break;
    }
  }

  g_armed = false;
  g_takeoff_sounded = false;               // 重置起飞音效标志（注意：g_takeoff_sounded 在主文件中，需 extern）
  // 紧急停止时不播放短鸣（已在 controlStep 中播放了 BUZ_KILL）
  if (reason != FS_KILL) {
    buzzerPlay(BUZ_SHORT_BEEP);            // 上锁短鸣
  }
  buzzerStopLoop();                        // 停止循环报警
  g_arm_inhibit = true;
  g_arm_hold_start_ms = 0;
  g_arm_latch = false;                     // 上锁清掉「保持锁」，下次仍需重新解锁
  g_web_arm_cmd = 0;                       // 丢掉尚未处理的网页 ARM 请求
  g_last_fs = reason;
  setStatusMsgFs(reason);                  // 设置状态消息（需 extern）
  altHoldReset();                          // 上锁时静默复位定高（避免再次解锁自动接管）
  g_cli_arm_request = false;               // 释放串口 CLI 的解锁请求，防止上锁后自动重新解锁
  resetAllPid();                           // 来自 control.ino
  motorsWriteAll(0.0f, 0.0f, 0.0f, 0.0f);  // 电机停转
}

// ============================================================================
// 解锁条件判断与状态机
// ============================================================================
/**
 * @brief 解锁开关的「上电时序锁」
 *
 * 为什么要它：解锁条件里只有「开关现在是否在上位」，没有「开关是从低位拨上去的」。
 * 于是当接收机一上电、解锁开关本来就在高位（换飞机时忘了拨回来、接收机失控保护值就是高位、
 * 或者 CH5 根本没分配而接收机输出一个高值）时，飞控会在 800 ms 后**自己解锁**。
 * 台架/机库里「没人碰它却四台电机一起转起来」基本都是这个原因。
 *
 * 规则：必须先收到过「开关在低位」的有效遥控帧，才允许解锁（Betaflight 的
 * "arming disabled: switch not in low position at power-up" 同款保护）。
 * CLI 的强制解锁（forceArmNow）不受此限。
 */
static bool s_arm_switch_low_seen = false;
static const uint32_t kArmSwitchFreshMs = 500;   // 判定「遥控帧有效」的时间窗
static uint32_t s_csc_in_ms = 0;                 // 内八手势开始保持的时刻（0 = 未在打手势）
static uint32_t s_csc_out_ms = 0;                // 外八手势开始保持的时刻

/**
 * @brief 检查是否满足解锁条件
 * @param rc 当前遥控指令
 * @return true 表示可以解锁，false 表示禁止解锁
 */
bool canArm(const RcCommand &rc) {
  if (g_config.debug_mode) return true;       // 调试模式：禁用锁定，跳过全部解锁检查
  if (!s_arm_switch_low_seen) return false;   // 开关没有先在低位出现过
  if (rc.throttle > kArmThrottleMax) return false;
  if (fabsf(rc.roll) > kStickCenterMax || fabsf(rc.pitch) > kStickCenterMax || fabsf(rc.yaw) > kStickCenterMax) return false;
  if (fabsf(g_roll_deg) > 45.0f || fabsf(g_pitch_deg) > 45.0f) return false;
  return true;
}

/**
 * @brief 查询「上电后解锁开关是否曾在低位出现过」
 *
 * 供 CLI `st` 与网页诊断显示：为 false 时飞控绝不会自动解锁，
 * 「开关一直拨在上位、飞控始终上锁」是设计行为，不是故障。
 */
bool armSwitchLowSeen() { return s_arm_switch_low_seen; }

/**
 * @brief 解锁/上锁状态机（在 controlStep 中周期性调用）
 * @param rc 当前遥控指令
 * @param now_ms 当前毫秒时间戳
 */
void updateArmingState(const RcCommand &rc, uint32_t now_ms) {
  // ---------- 网页 ARM 按钮的请求（WebSocket 跑在另一个任务，这里取走再处理） ----------
  const uint8_t web_cmd = g_web_arm_cmd;
  if (web_cmd != 0) {
    g_web_arm_cmd = 0;
    if (web_cmd == 1) {
      forceArmNow("网页 ARM 按钮");
    } else {
      forceDisarmNow("网页 ARM 按钮");
    }
  }

  // 调试模式（禁用锁定）：视为「开关时序已满足、无解锁禁止标志」
  // 电机故障（g_motor_fault）仍是硬红线：电机输出都不可用时解锁毫无意义。
  if (g_config.debug_mode) {
    s_arm_switch_low_seen = true;
    g_arm_inhibit = g_motor_fault;
  }

  const bool has_fs = (g_last_fs != FS_NONE);
  if (!rc.arm_request && rc.throttle <= kArmThrottleMax) g_arm_inhibit = g_motor_fault ? true : false;

  // 记录「开关在低位」这件事（必须是有效遥控帧，避免开机还没收到遥控就误判）
  const bool rc_fresh = (rc.last_ms != 0) && ((now_ms - rc.last_ms) <= kArmSwitchFreshMs);
  if (rc_fresh && !rc.arm_request && rc.throttle <= kArmThrottleMax) s_arm_switch_low_seen = true;

  // ---------- 摇杆手势（参考大疆 CSC）：内八解锁 / 外八上锁 ----------
  // 内八：油门最低 + 偏航最右 + 横滚最左 + 俯仰最左（两个摇杆都往内下方掰到底）
  const bool csc_thr = (rc.throttle <= kCscThrottleMax);
  const bool csc_in = rc_fresh && csc_thr &&
                      (rc.yaw >= kCscYawMin) &&
                      (rc.roll <= -kCscRollMin) &&
                      (rc.pitch <= -kCscPitchMin);
  // 外八：油门最低 + 偏航最左 + 横滚最右 + 俯仰最左（镜像手势，用于上锁）
  const bool csc_out = rc_fresh && csc_thr &&
                       (rc.yaw <= -kCscYawMin) &&
                       (rc.roll >= kCscRollMin) &&
                       (rc.pitch <= -kCscPitchMin);

  if (!g_armed) {
    motorsWriteAll(0.0f, 0.0f, 0.0f, 0.0f);
    if (g_motor_fault) { g_arm_hold_start_ms = 0; s_csc_in_ms = 0; return; }
    if (g_arm_inhibit) { g_arm_hold_start_ms = 0; s_csc_in_ms = 0; return; }

    // 内八：不依赖解锁开关（接收机可能根本没分配 CH5），保持 kCscHoldMs 后解锁
    if (csc_in) {
      if (s_csc_in_ms == 0) s_csc_in_ms = now_ms;
      if ((now_ms - s_csc_in_ms) >= kCscHoldMs) {
        s_csc_in_ms = 0;
        s_arm_switch_low_seen = true;
        g_arm_latch = true;          // 没有开关可回位，用保持锁防止解锁后立刻被上锁
        g_arm_inhibit = false;
        g_armed = true;
        g_last_fs = FS_NONE;
        setStatusMsg("ARMED (CSC)");
        resetAllPid();
        buzzerPlay(BUZ_LONG_BEEP);
        buzzerStopLoop();
        Serial.printf("[arm] 内八手势解锁成功（油门%.2f 横滚%.2f 俯仰%.2f 偏航%.2f）\n",
                      rc.throttle, rc.roll, rc.pitch, rc.yaw);
        return;
      }
    } else {
      s_csc_in_ms = 0;
    }

    if (rc.arm_request) {
      if (!s_arm_switch_low_seen) g_arm_hold_start_ms = 0;
      else if (rc.throttle > kArmThrottleMax) g_arm_hold_start_ms = 0;
      else if (fabsf(rc.roll) > kStickCenterMax || fabsf(rc.pitch) > kStickCenterMax || fabsf(rc.yaw) > kStickCenterMax) g_arm_hold_start_ms = 0;
      else if (fabsf(g_roll_deg) > 45.0f || fabsf(g_pitch_deg) > 45.0f) g_arm_hold_start_ms = 0;
      else if (canArm(rc)) {
        if (g_arm_hold_start_ms == 0) g_arm_hold_start_ms = now_ms;
        if ((now_ms - g_arm_hold_start_ms) >= kArmHoldMs) {
          g_armed = true; g_last_fs = FS_NONE; setStatusMsg("ARMED"); resetAllPid();
          buzzerPlay(BUZ_LONG_BEEP);   // 解锁成功长鸣
          buzzerStopLoop();            // 停止解锁等待的滴答声
        }
      }
    } else g_arm_hold_start_ms = 0;
    return;
  }

  // ---------- 已解锁 ----------
  // 外八手势上锁（油门下到底才能触发，飞行中不可能误触）
  if (csc_out) {
    if (s_csc_out_ms == 0) s_csc_out_ms = now_ms;
    if ((now_ms - s_csc_out_ms) >= kCscHoldMs) {
      s_csc_out_ms = 0;
      Serial.println(F("[arm] 外八手势上锁"));
      forceDisarmNow("外八手势");
      return;
    }
  } else {
    s_csc_out_ms = 0;
  }

  // ---------- 明确的「不自动上锁」策略（按用户要求，所有模式统一） ----------
  // 以前这里有一条：解锁通道回低位 / 油门回零 → 立刻 disarmNow(FS_MANUAL)。
  // 实测在 MC8C 上非常容易被误触发（接收机把摇杆回中当成"通道回低位"，
  // 或者通道顺序不是 AETR 时油门通道读到 0），飞控会在飞行中自己上锁、掉下来。
  // 现在改为：**上锁只能由显式动作触发** ——
  //   · CLI / 网页的 disarm、紧急上锁按钮
  //   · 外八手势
  //   · 安全保护（倾角超限、遥控超时、IMU 失效…；调试模式下这几条也被静默忽略）
  // 也就是说：解锁后即使把油门/解锁通道收到最低，飞控也保持解锁，直到你主动上锁。
  if (rc.arm_request) g_arm_latch = false;   // 只更新保持锁状态，不再联动上锁
}

/**
 * @brief 打印内八/外八手势的实时判定（CLI `csc` 命令调用）
 *
 * 为什么需要：手势解锁的四根杆阈值和遥控器的实际行程强相关（不同接收机的量程、
 * 甚至同一个遥控器不同通道的行程都可能不一样）。这里把「当前值 / 阈值 / 是否达标」
 * 一次打全，飞手只要看着屏幕把杆掰到底，就知道差哪一根杆。
 */
void armCscStatus() {
  const RcCommand rc = getRcCommand();
  const uint32_t now_ms = millis();
  const uint32_t ref = (rc.last_ms != 0) ? rc.last_ms : now_ms;
  const bool rc_fresh = (rc.last_ms != 0) && ((now_ms - ref) <= kArmSwitchFreshMs);

  const bool ok_thr = (rc.throttle <= kCscThrottleMax);
  const bool ok_yaw = (rc.yaw >= kCscYawMin);
  const bool ok_roll = (rc.roll <= -kCscRollMin);
  const bool ok_pitch = (rc.pitch <= -kCscPitchMin);

  const char *src_name = "无";
  if (rc.last_ms != 0) {
    switch ((uint8_t)g_rc_source) {
      case 1: src_name = "实体遥控"; break;
      case 2: src_name = "网页遥控"; break;
      case 3: src_name = "CLI"; break;
      default: src_name = "未知"; break;
    }
  }

  Serial.println(F("──────── 内八解锁手势自检（两个摇杆掰内下方：油门最低 + 偏航最右 + 横滚最左 + 俯仰最左）────────"));
  Serial.printf("  遥控帧：%s   来源：%s\n", rc_fresh ? "有效" : "无/超时", src_name);
  Serial.printf("  油门 %+.2f  需 <= %+.2f   %s\n", rc.throttle, kCscThrottleMax, ok_thr ? "✓" : "✗");
  Serial.printf("  横滚 %+.2f  需 <= %+.2f   %s\n", rc.roll, -kCscRollMin, ok_roll ? "✓" : "✗");
  Serial.printf("  俯仰 %+.2f  需 <= %+.2f   %s\n", rc.pitch, -kCscPitchMin, ok_pitch ? "✓" : "✗");
  Serial.printf("  偏航 %+.2f  需 >= %+.2f   %s\n", rc.yaw, kCscYawMin, ok_yaw ? "✓" : "✗");

  const bool all_ok = rc_fresh && ok_thr && ok_roll && ok_pitch && ok_yaw;
  if (all_ok) {
    const uint32_t held = (s_csc_in_ms == 0) ? 0 : (now_ms - s_csc_in_ms);
    Serial.printf("  判定：四根杆都到位，继续保持 %lu / %lu ms 即解锁\n",
                  (unsigned long)held, (unsigned long)kCscHoldMs);
  } else {
    Serial.println(F("  判定：未达标（✗ 的那几项把杆再掰到底；若行程不够，可改 config.h 的 kCsc* 阈值）"));
  }
  if (g_armed) {
    Serial.println(F("  当前已解锁：外八（油门最低 + 偏航最左 + 横滚最右 + 俯仰最左）保持后可上锁"));
  }
  Serial.printf("  飞行器状态：%s   上锁限制：%s\n", g_armed ? "已解锁" : "已上锁", g_arm_inhibit ? "有" : "无");
}

// ============================================================================
// 强制解锁 / 强制上锁（串口 CLI 台架调试用）
// ============================================================================
/**
 * @brief 判断当前为什么解不了锁（给 CLI/网页显示人话原因）
 *
 * 原来只有一个 bool canArm()，飞手/调试时只知道「解不了」，不知道为什么。
 * 这里把每个卡点单独说出来，省掉反复试错。
 */
const char *armBlockReason(const RcCommand &rc) {
  if (g_motor_fault) return "电机输出不可用（kEnableMotorOutputs=0 或电机引脚非法）";
  if (g_config.debug_mode) return "调试模式：解锁检查已禁用（仅用 g_motor_fault 兜底）";
  if (g_arm_inhibit) return "存在解锁禁止标志（上锁后必须先把油门收到底再解锁，或直接用 CLI arm 强制放行）";
  if (!s_arm_switch_low_seen) return "上电时解锁通道已经在上位（先把开关拨到低位，再拨上去；CLI arm 可强制放行）";
  if (rc.throttle > kArmThrottleMax) return "油门不在最低位（必须 <= 5%）";
  if (fabsf(rc.roll) > kStickCenterMax || fabsf(rc.pitch) > kStickCenterMax ||
      fabsf(rc.yaw) > kStickCenterMax) return "摇杆不在中位";
  if (fabsf(g_roll_deg) > 45.0f || fabsf(g_pitch_deg) > 45.0f) return "机身倾角超过 45°";
  return "未知";
}

/**
 * @brief 强制解锁：跳过 canArm 与 g_arm_inhibit，直接进入已解锁状态
 *
 * 用途：台架调试（没接遥控器 / 摇杆不在中位 / 姿态倾着放）时也想让控制回路跑起来。
 * 安全边界：
 *   · 仍然拒绝 g_motor_fault（电机引脚本身不可用时解锁没有意义）
 *   · 解锁后油门仍由摇杆决定，油门在最低位时电机依旧是 0（不会自己转起来）
 *   · 仍然受倾斜保护、遥控超时保护、KILL 约束
 */
bool forceArmNow(const char *why) {
  if (g_motor_fault) {
    Serial.println("[arm] 强制解锁被拒：电机输出不可用（先看启动日志里的 [motor] 报错）");
    return false;
  }
  g_arm_inhibit = false;
  g_arm_hold_start_ms = 0;
  s_arm_switch_low_seen = true;   // 强制解锁后视为开关时序已满足，避免上锁后又被这条卡住
  g_arm_latch = true;             // 保持锁：解锁通道在低位也不再立刻上锁（开关拨高可交还控制）
  g_armed = true;
  g_last_fs = FS_NONE;
  setStatusMsg("ARMED (FORCED)");
  resetAllPid();
  buzzerPlay(BUZ_LONG_BEEP);
  buzzerStopLoop();
  Serial.printf("[arm] 已强制解锁（%s）：跳过油门/杆位/倾角检查；台架调试请务必拆桨\n",
                (why != nullptr) ? why : "CLI");
  return true;
}

/**
 * @brief 强制上锁：不播放故障音、不残留解锁请求，用于台架一键停机
 */
void forceDisarmNow(const char *why) {
  disarmNow(FS_MANUAL);
  Serial.printf("[arm] 已强制上锁（%s）：电机已停转，PID 已复位\n",
                (why != nullptr) ? why : "CLI");
}
