/**
 * @file rc.ino
 * @brief 遥控指令存储与 WebSocket 命令处理
 * @brief 淘宝店: 耀坤智联（提供本项目所需电子元器件套件，基础元件仅需9.9元） ； 
 * @brief 哔哩哔哩B站：耀坤智联 ； 
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 * 本文件包含：
 *   - 遥控指令的线程安全存储 (getRcCommand/setRcCommand)
 *   - WebSocket 消息处理 (PID调参、配置修改、校准、电机测试、遥控指令等)
 */

#include "drone_types.h"
#include "config.h"
#include <ESPAsyncWebServer.h>

// ============================================================================
// 遥控指令存储（临界区保护）
// ============================================================================
RcCommand g_rc = {0.0f, 0.0f, 0.0f, 0.0f, false, 0};
portMUX_TYPE g_rcMux = portMUX_INITIALIZER_UNLOCKED;

// 【创新点：多网页互斥】第一个连上的网页为「控制者」，其余为只读旁观者。
// 控制者断开后，下一台发指令的网页自动接任（先到先得）。
static uint32_t s_ws_controller_id = 0;

/**
 * @brief 获取当前遥控指令（线程安全 + 优先级仲裁）
 *
 * 【创新点：控制优先级】
 *   实体遥控与网页遥控可能同时在线，必须明确「冲突时谁说话算数」：
 *     - 默认 kRcPriorityExtFirst：实体遥控有新鲜帧就用它，否则用网页；
 *     - kRcPriorityWebFirst：网页有新鲜指令就用它，否则用实体遥控。
 *   两者都失效时返回「较新」的那一个（其 last_ms 会让原有 CMD_TIMEOUT 故障保护触发）。
 *   同时更新 g_rc_source 供遥测/界面显示当前控制来源。
 */
RcCommand getRcCommand() {
  RcCommand web, ext;
  portENTER_CRITICAL(&g_rcMux);
  web = g_rc;
  portEXIT_CRITICAL(&g_rcMux);
  portENTER_CRITICAL(&g_rcExtMux);
  ext = g_rc_ext;
  portEXIT_CRITICAL(&g_rcExtMux);

  uint8_t prio = kRcPriorityExtFirst;
  portENTER_CRITICAL(&g_cfgMux);
  prio = g_config.rc_priority;
  portEXIT_CRITICAL(&g_cfgMux);

  const uint32_t now = millis();
  const bool web_fresh = (web.last_ms != 0) && ((now - web.last_ms) < kWebCmdFreshMs);
  const bool ext_fresh = (ext.last_ms != 0) && ((now - ext.last_ms) < kExtRcTimeoutMs);

  RcCommand out = web;
  RcSource src = RC_SRC_NONE;

  if (prio == kRcPriorityWebFirst) {
    if (web_fresh) { out = web; src = RC_SRC_WEB; }
    else if (ext_fresh) { out = ext; src = RC_SRC_EXT; }
    else { out = (web.last_ms >= ext.last_ms) ? web : ext; }
  } else {
    if (ext_fresh) { out = ext; src = RC_SRC_EXT; }
    else if (web_fresh) { out = web; src = RC_SRC_WEB; }
    else { out = (ext.last_ms >= web.last_ms) ? ext : web; }
  }

  // 串口 CLI 的解锁请求（与遥控取或，仍然交给状态机做全部安全检查）
  // 注意：g_arm_latch（网页/内八手势解锁后的保持锁）不能在这里取或——它是「不要自动上锁」的
  // 标志而不是解锁请求，混进 arm_request 会让状态机误判为「开关被拨到高位」而立刻把锁清掉。
  if (g_cli_arm_request) out.arm_request = true;

  // 油门零点死区：接收机报「油门最低」通常是 0.02 而不是 0。
  // 按 0 处理，解锁条件（油门 <= kArmThrottleMax）与电机输出都不会被这 2% 卡住。
  if (out.throttle < kThrottleZeroBand) out.throttle = 0.0f;

  g_rc_source = src;
  return out;
}

/**
 * @brief 设置遥控指令（线程安全）
 * @param throttle     油门 0~1
 * @param roll         横滚 -1~1
 * @param pitch        俯仰 -1~1
 * @param yaw          偏航 -1~1
 * @param arm_request  解锁请求 true/false
 */
void setRcCommand(float throttle, float roll, float pitch, float yaw, bool arm_request) {
  portENTER_CRITICAL(&g_rcMux);
  g_rc.throttle = clampf(throttle, 0.0f, 1.0f);
  g_rc.roll = clampf(roll, -1.0f, 1.0f);
  g_rc.pitch = clampf(pitch, -1.0f, 1.0f);
  g_rc.yaw = clampf(yaw, -1.0f, 1.0f);
  g_rc.arm_request = arm_request;
  g_rc.last_ms = millis();
  portEXIT_CRITICAL(&g_rcMux);
}

// ============================================================================
// WebSocket 命令处理
// ============================================================================

// 外部变量声明（定义在其他模块）
extern AsyncWebSocket g_ws;
extern bool g_websocket_connected;
extern bool g_armed;
extern bool g_motor_fault;
extern volatile bool g_tunings_dirty;
extern Tunings g_tunings;
extern RuntimeConfig g_config;
extern FilterMode g_filter_mode;
extern portMUX_TYPE g_cfgMux;

// 外部函数声明
extern void requestKill(uint8_t reason);
extern void saveTunings();
extern void stopMotorTest();
extern bool startMotorTest(uint8_t index, float throttle, uint32_t duration_ms);
extern void setBuzzerMute(bool mute);
extern void setTakeoffRepeat(uint8_t times);
extern void requestCalibration(uint8_t req);
extern void setStatusMsg(const char* msg);
extern bool isBuzzerMuted();
extern uint8_t getTakeoffRepeat();

/**
 * @brief 发送飞控配置参数给客户端
 */
static void sendCfgToClient(AsyncWebSocketClient *client) {
  if (client == nullptr) return;
  Tunings t;
  RuntimeConfig cfg;
  FilterMode imu = kFilterMode;
  portENTER_CRITICAL(&g_cfgMux);
  t = g_tunings;
  cfg = g_config;
  imu = g_filter_mode;
  portEXIT_CRITICAL(&g_cfgMux);
  char buf[560];
  snprintf(buf, sizeof(buf),
    "{\"type\":\"cfg\",\"imu_filter\":%u,\"angle\":{\"kp\":%.6f,\"ki\":%.6f,\"kd\":%.6f},"
    "\"rate\":{\"kp\":%.6f,\"ki\":%.6f,\"kd\":%.6f},"
    "\"yaw\":{\"kp\":%.6f,\"ki\":%.6f,\"kd\":%.6f},"
    "\"limits\":{\"max_angle\":%.2f,\"max_yaw_rate\":%.2f,\"tilt_disarm\":%.2f,"
    "\"cmd_timeout\":%lu,\"telem_ms\":%lu,"
    "\"torque_min\":%.3f,\"torque_slope\":%.3f},"
    "\"buzzer_mute\":%d,\"takeoff_repeat\":%d,\"rc_priority\":%d}",
    (unsigned int)imu,
    t.angle.kp, t.angle.ki, t.angle.kd,
    t.rate.kp, t.rate.ki, t.rate.kd,
    t.yaw.kp, t.yaw.ki, t.yaw.kd,
    cfg.max_angle_deg, cfg.max_yaw_rate_dps, cfg.tilt_disarm_deg,
    (unsigned long)cfg.cmd_timeout_ms, (unsigned long)cfg.telem_period_ms,
    cfg.torque_scale_min, cfg.torque_scale_slope,
    (int)isBuzzerMuted(), (int)getTakeoffRepeat(), (int)cfg.rc_priority);
  client->text(buf);
}

/**
 * @brief 发送应答消息（成功/失败）
 */
static void sendAck(AsyncWebSocketClient *client, const char *op, const char *tag, bool ok, const char *msg) {
  if (client == nullptr || op == nullptr) return;
  const bool has_tag = (tag != nullptr && tag[0] != '\0');
  const bool has_msg = (msg != nullptr && msg[0] != '\0');
  char buf[160];
  if (has_tag && has_msg) {
    snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"op\":\"%s\",\"tag\":\"%s\",\"ok\":%d,\"msg\":\"%s\"}", op, tag, ok ? 1 : 0, msg);
  } else if (has_tag) {
    snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"op\":\"%s\",\"tag\":\"%s\",\"ok\":%d}", op, tag, ok ? 1 : 0);
  } else if (has_msg) {
    snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"op\":\"%s\",\"ok\":%d,\"msg\":\"%s\"}", op, ok ? 1 : 0, msg);
  } else {
    snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"op\":\"%s\",\"ok\":%d}", op, ok ? 1 : 0);
  }
  client->text(buf);
}

/**
 * @brief 应用一组 PID 参数（WebSocket 与串口 CLI 共用）
 * @return true 表示 tag 合法且参数已写入
 */
bool applyPidTuning(const char *tag, float kp, float ki, float kd) {
  if (tag == nullptr) return false;
  if (!isFinitef(kp) || !isFinitef(ki) || !isFinitef(kd)) return false;
  bool ok = true;
  portENTER_CRITICAL(&g_cfgMux);
  if (strcmp(tag, "ANGLE") == 0) {
    g_tunings.angle.kp = kp; g_tunings.angle.ki = ki; g_tunings.angle.kd = kd;
    g_tunings_dirty = true;
  } else if (strcmp(tag, "RATE") == 0) {
    g_tunings.rate.kp = kp; g_tunings.rate.ki = ki; g_tunings.rate.kd = kd;
    g_tunings_dirty = true;
  } else if (strcmp(tag, "YAW") == 0) {
    g_tunings.yaw.kp = kp; g_tunings.yaw.ki = ki; g_tunings.yaw.kd = kd;
    g_tunings_dirty = true;
  } else {
    ok = false;
  }
  portEXIT_CRITICAL(&g_cfgMux);
  return ok;
}

/**
 * @brief 处理 PID 参数设置命令（WebSocket）
 */
static void handlePidMsg(char *saveptr) {
  const char *tag = strtok_r(nullptr, ",", &saveptr);
  const char *kp_s = strtok_r(nullptr, ",", &saveptr);
  const char *ki_s = strtok_r(nullptr, ",", &saveptr);
  const char *kd_s = strtok_r(nullptr, ",", &saveptr);
  if (tag == nullptr || kp_s == nullptr || ki_s == nullptr || kd_s == nullptr) return;
  applyPidTuning(tag, atof(kp_s), atof(ki_s), atof(kd_s));
}

/**
 * @brief 应用一项运行时配置（WebSocket CFG 与串口 CLI 共用）
 * @return true 表示 key 合法
 */
bool applyConfigValue(const char *key, const char *val_s) {
  if (key == nullptr || val_s == nullptr) return false;
  const float vf = atof(val_s);
  const uint32_t vu = atoi(val_s);
  bool ok = true;
  portENTER_CRITICAL(&g_cfgMux);
  if (strcmp(key, "MAX_ANGLE") == 0) {
    if (isFinitef(vf)) g_config.max_angle_deg = clampf(vf, kMinMaxAngleDeg, kMaxMaxAngleDeg);
  } else if (strcmp(key, "MAX_YAW_RATE") == 0) {
    if (isFinitef(vf)) g_config.max_yaw_rate_dps = clampf(vf, kMinMaxYawRateDps, kMaxMaxYawRateDps);
  } else if (strcmp(key, "TILT_DISARM") == 0) {
    if (isFinitef(vf)) g_config.tilt_disarm_deg = clampf(vf, kMinTiltDisarmDeg, kMaxTiltDisarmDeg);
  } else if (strcmp(key, "CMD_TIMEOUT") == 0) {
    g_config.cmd_timeout_ms = clampu32(vu, kMinCmdTimeoutMs, kMaxCmdTimeoutMs);
  } else if (strcmp(key, "TELEM_MS") == 0) {
    g_config.telem_period_ms = clampu32(vu, kMinTelemPeriodMs, kMaxTelemPeriodMs);
  } else if (strcmp(key, "TORQUE_MIN") == 0) {
    if (isFinitef(vf)) g_config.torque_scale_min = clampf(vf, kMinTorqueScaleMin, kMaxTorqueScaleMin);
  } else if (strcmp(key, "TORQUE_SLOPE") == 0) {
    if (isFinitef(vf)) g_config.torque_scale_slope = clampf(vf, kMinTorqueScaleSlope, kMaxTorqueScaleSlope);
  } else if (strcmp(key, "RC_PRIORITY") == 0) {
    if (vu <= (uint32_t)kRcPriorityWebFirst) g_config.rc_priority = (uint8_t)vu;
  } else if (strcmp(key, "DEBUG") == 0) {
    g_config.debug_mode = (vu != 0) ? 1 : 0;   // 调试模式：禁用锁定（由调用方决定是否落盘）
  } else if (strcmp(key, "AH_KP") == 0) {
    if (isFinitef(vf)) g_ah_kp = clampf(vf, 0.0f, 5.0f);
  } else if (strcmp(key, "AH_KI") == 0) {
    if (isFinitef(vf)) g_ah_ki = clampf(vf, 0.0f, 2.0f);
  } else if (strcmp(key, "AH_KD") == 0) {
    if (isFinitef(vf)) g_ah_kd = clampf(vf, 0.0f, 5.0f);
  } else if (strcmp(key, "AH_MAX_CORR") == 0) {
    if (isFinitef(vf)) g_ah_max_corr = clampf(vf, 0.0f, 1.0f);
  } else if (strcmp(key, "IMU_FILTER") == 0) {
    if (!g_armed && vu <= (uint32_t)FILTER_COMP) g_filter_mode = (FilterMode)vu;
  } else {
    ok = false;
  }
  portEXIT_CRITICAL(&g_cfgMux);
  return ok;
}

/**
 * @brief 处理配置修改命令（WebSocket）
 */
static void handleCfgMsg(char *saveptr) {
  const char *key = strtok_r(nullptr, ",", &saveptr);
  const char *val_s = strtok_r(nullptr, ",", &saveptr);
  if (!applyConfigValue(key, val_s)) return;
  // 调试模式（禁用锁定）按设计「切换即持久化」：不依赖前端再发一次 SAVE
  if (key != nullptr && strcmp(key, "DEBUG") == 0) saveTunings();
}

/**
 * @brief WebSocket 文本消息总入口 （遥控指令、PID 调参、校准、电机测试等）
 */
static void handleWsText(AsyncWebSocketClient *client, char *msg) {
  if (msg == nullptr) return;
  if (strcmp(msg, "K") == 0) { requestKill(FS_KILL); return; }
  if (strcmp(msg, "GET") == 0) { sendCfgToClient(client); sendAck(client, "GET", nullptr, true, nullptr); return; }
  if (strcmp(msg, "SAVE") == 0) { saveTunings(); sendAck(client, "SAVE", nullptr, true, nullptr); return; }
  char *saveptr = nullptr;
  char *head = strtok_r(msg, ",", &saveptr);
  if (head == nullptr) return;
  if (strcmp(head, "PID") == 0) { handlePidMsg(saveptr); return; }
  if (strcmp(head, "CFG") == 0) { handleCfgMsg(saveptr); return; }
  if (strcmp(head, "CAL") == 0) {
    const char *tag = strtok_r(nullptr, ",", &saveptr);
    if (tag == nullptr) { sendAck(client, "CAL", nullptr, false, "BAD"); return; }
    if (g_armed) { sendAck(client, "CAL", tag, false, "ARMED"); return; }
    if (strcmp(tag, "LEVEL") == 0) { requestCalibration(CAL_REQ_LEVEL); sendAck(client, "CAL", tag, true, "QUEUED"); return; }
    if (strcmp(tag, "GYRO") == 0) { requestCalibration(CAL_REQ_GYRO); sendAck(client, "CAL", tag, true, "QUEUED"); return; }
    if (strcmp(tag, "BARO") == 0) { g_baro_cal_request = true; sendAck(client, "CAL", tag, true, "QUEUED"); return; }
    sendAck(client, "CAL", tag, false, "BAD"); return;
  }
  if (strcmp(head, "MTEST") == 0) {
    const char *tag = strtok_r(nullptr, ",", &saveptr);
    if (tag == nullptr) { sendAck(client, "MTEST", nullptr, false, "BAD"); return; }
    if (strcmp(tag, "STOP") == 0) { stopMotorTest(); sendAck(client, "MTEST", "STOP", true, "OK"); return; }
    char *endptr = nullptr;
    const long idx_long = strtol(tag, &endptr, 10);
    if (endptr == tag || *endptr != '\0') { sendAck(client, "MTEST", tag, false, "BAD"); return; }
    const char *t_s = strtok_r(nullptr, ",", &saveptr);
    const char *ms_s = strtok_r(nullptr, ",", &saveptr);
    if (t_s == nullptr || ms_s == nullptr) { sendAck(client, "MTEST", tag, false, "BAD"); return; }
    if (g_armed) { sendAck(client, "MTEST", tag, false, "ARMED"); return; }
    if (g_motor_fault) { sendAck(client, "MTEST", tag, false, "MOTOR_FAIL"); return; }
    const RcCommand rc = getRcCommand();
    if (rc.arm_request || rc.throttle > kArmThrottleMax) { sendAck(client, "MTEST", tag, false, "RC_ACTIVE"); return; }
    if (idx_long < 0 || idx_long > 3) { sendAck(client, "MTEST", tag, false, "BAD_IDX"); return; }
    const float thr = (float)atof(t_s);
    const uint32_t ms = (uint32_t)atoi(ms_s);
    if (!startMotorTest((uint8_t)idx_long, thr, ms)) { sendAck(client, "MTEST", tag, false, "BAD"); return; }
    sendAck(client, "MTEST", tag, true, "RUN"); return;
  }
  // 蜂鸣器全局静音开关
  if (strcmp(head, "BUZZER_MUTE") == 0) {
    const char *val_s = strtok_r(nullptr, ",", &saveptr);
    if (val_s) {
      bool mute = (atoi(val_s) != 0);
      setBuzzerMute(mute);
      saveTunings();
      sendAck(client, "BUZZER_MUTE", nullptr, true, mute ? "MUTED" : "UNMUTED");
    } else {
      sendAck(client, "BUZZER_MUTE", nullptr, false, "BAD");
    }
    return;
  }
  // 设置起飞音效重复次数
  if (strcmp(head, "TAKEOFF_REPEAT") == 0) {
    const char *val_s = strtok_r(nullptr, ",", &saveptr);
    if (val_s) {
      uint8_t times = (uint8_t)atoi(val_s);
      setTakeoffRepeat(times);
      saveTunings();
      sendAck(client, "TAKEOFF_REPEAT", nullptr, true, "OK");
    } else {
      sendAck(client, "TAKEOFF_REPEAT", nullptr, false, "BAD");
    }
    return;
  }
  // 定高开关（创新点：气压/激光定高）
  if (strcmp(head, "AH") == 0) {
    const char *val_s = strtok_r(nullptr, ",", &saveptr);
    if (val_s == nullptr) { sendAck(client, "AH", nullptr, false, "BAD"); return; }
    const bool ok = altHoldRequest(atoi(val_s) != 0);
    sendAck(client, "AH", nullptr, ok, altHoldEngaged() ? "ON" : "OFF");
    return;
  }
  // 解锁 / 上锁按钮（网页 ARM 开关）
  // 说明：WebSocket 回调跑在 async_tcp 任务里，不能在这里直接动解锁状态机
  // （会跨任务写 g_armed、播蜂鸣器、复位 PID），所以只置一个请求标志，
  // 由控制循环里的 updateArmingState() 取走并执行 forceArmNow()/forceDisarmNow()。
  if (strcmp(head, "ARM") == 0) {
    if (client == nullptr) return;
    if (s_ws_controller_id != 0 && client->id() != s_ws_controller_id) {
      sendAck(client, "ARM", nullptr, false, "SPECTATOR");
      return;
    }
    const char *val_s = strtok_r(nullptr, ",", &saveptr);
    if (val_s == nullptr) { sendAck(client, "ARM", nullptr, false, "BAD"); return; }
    const int want = atoi(val_s);
    if (want != 0 && want != 1) { sendAck(client, "ARM", nullptr, false, "BAD"); return; }
    g_web_arm_cmd = (want != 0) ? 1 : 2;
    sendAck(client, "ARM", nullptr, true, (want != 0) ? "ARM_REQUESTED" : "DISARM_REQUESTED");
    return;
  }
  // 遥控指令 C 命令（关键部分）
  if (strcmp(head, "C") == 0) {
    // 多网页互斥：只有控制者的摇杆指令生效；控制者空缺时由当前发令者接任
    if (client == nullptr) return;
    if (s_ws_controller_id == 0) s_ws_controller_id = client->id();
    if (client->id() != s_ws_controller_id) return;  // 旁观者：忽略
    const char *t_s = strtok_r(nullptr, ",", &saveptr);
    const char *r_s = strtok_r(nullptr, ",", &saveptr);
    const char *p_s = strtok_r(nullptr, ",", &saveptr);
    const char *y_s = strtok_r(nullptr, ",", &saveptr);
    const char *a_s = strtok_r(nullptr, ",", &saveptr);
    if (t_s == nullptr || r_s == nullptr || p_s == nullptr || y_s == nullptr || a_s == nullptr) return;
    setRcCommand(atof(t_s), atof(r_s), atof(p_s), atof(y_s), atoi(a_s) != 0);
    return;
  }
}

/**
 * @brief 当前网页控制者的客户端 id（0 = 无控制者），供串口 CLI 的 web 命令显示
 */
uint32_t wsControllerId() { return s_ws_controller_id; }

/**
 * @brief WebSocket 事件回调
 */
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  (void)server; (void)arg;
  if (type == WS_EVT_CONNECT) {
    g_websocket_connected = true;
    // 第一个连上的网页取得控制权；后续网页只读（可看遥测、改参数，但不能操控摇杆）
    if (s_ws_controller_id == 0) {
      s_ws_controller_id = client->id();
    } else if (client != nullptr) {
      client->text("{\"type\":\"ack\",\"op\":\"ROLE\",\"ok\":0,\"msg\":\"SPECTATOR\"}");
    }
    sendCfgToClient(client);
    return;
  }
  if (type == WS_EVT_DISCONNECT) {
    g_websocket_connected = false;
    if (client != nullptr && client->id() == s_ws_controller_id) s_ws_controller_id = 0;
    // 【优先级配合】只有实体遥控不在线时，网页断开才触发紧急上锁；
    // 若实体遥控在线，它会按优先级接管，不应误杀。
    if (!rcExtActive()) requestKill(FS_WS_DISCONNECT);
    return;
  }
  if (type != WS_EVT_DATA) return;
  AwsFrameInfo *info = (AwsFrameInfo*)arg;
  if (info == nullptr) return;
  if (!info->final || info->index != 0 || info->len != len) return;
  if (info->opcode != WS_TEXT) return;
  char buf[192];
  const size_t copy_len = (len < (sizeof(buf)-1)) ? len : (sizeof(buf)-1);
  memcpy(buf, data, copy_len);
  buf[copy_len] = '\0';
  handleWsText(client, buf);
}