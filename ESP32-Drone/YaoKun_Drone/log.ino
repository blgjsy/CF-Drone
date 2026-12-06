/**
 * @file log.ino
 * @brief 轻量事件日志（环形缓冲）——给串口 CLI 的 log 命令用
 *
 * 设计：
 *   - 由 setStatusMsg() 自动记录，所以「解锁/上锁、故障、校准、定高开关、
 *     传感器缺失、RC 切换」等所有状态变化都会进日志，不需要在每个模块里手动埋点。
 *   - 环形缓冲 32 条，单条约 44 字节，共约 1.5 KB 静态内存。
 *   - 相同消息自动去重（连续相同的只记一条），避免周期刷屏把有用信息挤掉。
 *   - 写入在临界区内完成（时间戳在进入临界区前取好），对控制循环影响可忽略。
 *
 * @brief 淘宝店: 耀坤智联 https://shop35432590.taobao.com/
 * @brief 哔哩哔哩B站：耀坤智联 ；
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 */

#include "drone_types.h"
#include "config.h"
#include <string.h>

#define LOG_EVENT_COUNT 32      // 环形缓冲条数（改大只是多占内存）
#define LOG_MSG_LEN     44      // 单条消息最大长度（含结尾 0）

struct LogEntry {
  uint32_t ms;            // 时间戳（毫秒）
  char msg[LOG_MSG_LEN];  // 状态消息
};

static LogEntry s_log[LOG_EVENT_COUNT];
static uint8_t s_head = 0;    // 下一个写入位置
static uint8_t s_count = 0;   // 当前有效条数（≤ LOG_EVENT_COUNT）
static portMUX_TYPE s_logMux = portMUX_INITIALIZER_UNLOCKED;

/**
 * @brief 追加一条事件（由 setStatusMsg 调用）
 * @param msg 事件文本；nullptr 或空串忽略
 */
void logEvent(const char *msg) {
  if (msg == nullptr || msg[0] == '\0') return;

  const uint32_t now_ms = millis();   // 在临界区外取时间，缩短关中断时间

  portENTER_CRITICAL(&s_logMux);
  // 去重：与上一条相同则直接返回（周期任务反复设置同一消息时不会刷屏）
  if (s_count > 0) {
    const uint8_t last = (uint8_t)((s_head + LOG_EVENT_COUNT - 1) % LOG_EVENT_COUNT);
    if (strncmp(s_log[last].msg, msg, LOG_MSG_LEN - 1) == 0) {
      portEXIT_CRITICAL(&s_logMux);
      return;
    }
  }
  LogEntry &e = s_log[s_head];
  e.ms = now_ms;
  strncpy(e.msg, msg, LOG_MSG_LEN - 1);
  e.msg[LOG_MSG_LEN - 1] = '\0';
  s_head = (uint8_t)((s_head + 1) % LOG_EVENT_COUNT);
  if (s_count < LOG_EVENT_COUNT) s_count++;
  portEXIT_CRITICAL(&s_logMux);
}

/** @brief 当前日志条数 */
uint8_t logEventCount() {
  portENTER_CRITICAL(&s_logMux);
  const uint8_t n = s_count;
  portEXIT_CRITICAL(&s_logMux);
  return n;
}

/**
 * @brief 按时间顺序读取一条（order=0 为最旧的一条）
 * @param order 0..count-1
 * @param ms    输出时间戳
 * @param msg   输出消息缓冲
 * @param n     缓冲长度
 * @return true 表示读取成功
 */
bool logEventGet(uint8_t order, uint32_t *ms, char *msg, size_t n) {
  bool ok = false;
  portENTER_CRITICAL(&s_logMux);
  if (order < s_count && msg != nullptr && n > 0) {
    // 最旧一条的位置：写满后 head 指向最旧，未满时为 0
    const uint8_t oldest = (s_count < LOG_EVENT_COUNT) ? 0 : s_head;
    const uint8_t idx = (uint8_t)((oldest + order) % LOG_EVENT_COUNT);
    if (ms != nullptr) *ms = s_log[idx].ms;
    strncpy(msg, s_log[idx].msg, n - 1);
    msg[n - 1] = '\0';
    ok = true;
  }
  portEXIT_CRITICAL(&s_logMux);
  return ok;
}

/** @brief 清空日志 */
void logEventClear() {
  portENTER_CRITICAL(&s_logMux);
  s_head = 0;
  s_count = 0;
  s_log[0].msg[0] = '\0';
  portEXIT_CRITICAL(&s_logMux);
}
