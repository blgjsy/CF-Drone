// ============================================================================
// 文件名：drone_types.h
// 描述：全局类型定义、枚举、工具函数、跨模块函数声明
//       本文件作为飞控项目的“公共头文件”，所有模块都应包含它。
//       它不包含任何硬件相关定义（引脚等），只定义数据类型和接口。

//       重要：硬件模块函数（ledInit, buzzerInit, motorInit 等）声明为普通外部函数，
//             它们的实现在 hardware.ino 中。
//             多数控制、故障保护、遥测函数已拆分为独立模块，并在本文件中提供了 extern 声明。
//             仅有 controlStep 等少数函数仍保留 static，因其完全封装在主文件内部。
// ============================================================================
#ifndef DRONE_TYPES_H_
#define DRONE_TYPES_H_

#include <Arduino.h>
#include <math.h>
#include "config.h"
// ============================================================================
// 第二部分：工具函数（内联，避免重复定义）
// ============================================================================

/**
 * @brief 单精度浮点数限幅
 * @param v 输入值
 * @param vmin 最小值
 * @param vmax 最大值
 * @return 限幅后的值
 */
static inline float clampf(float v, float vmin, float vmax) {
  if (v < vmin) return vmin;
  if (v > vmax) return vmax;
  return v;
}

/**
 * @brief 32 位无符号整数限幅
 * @param v 输入值
 * @param vmin 最小值
 * @param vmax 最大值
 * @return 限幅后的值
 */
static inline uint32_t clampu32(uint32_t v, uint32_t vmin, uint32_t vmax) {
  if (v < vmin) return vmin;
  if (v > vmax) return vmax;
  return v;
}

/**
 * @brief 判断浮点数是否为有限值（非无穷、非 NaN）
 * @param v 输入值
 * @return true 为有限值，false 为无穷或 NaN
 */
static inline bool isFinitef(float v) {
  return isfinite(v) != 0;
}

/**
 * @brief 引脚在当前芯片上是否存在
 *
 * 为什么需要：`ledcAttachChannel()` 等外设 API **不检查引脚是否属于本芯片**
 * （已核对 arduino-esp32 3.x 源码），对不存在的引脚会越界访问引脚管理器，
 * 直接卡死并被看门狗复位。经典 ESP32 只有 GPIO0~39，而 S3 板型的配置里
 * 会出现 GPIO41 这类引脚，所以所有引脚初始化前都必须先过这一关。
 *
 * @param pin 引脚号
 * @return true 表示该引脚在当前芯片上存在
 */
static inline bool pinExists(int pin) {
#if defined(ARDUINO_ARCH_ESP32)
  if (pin < 0 || pin >= SOC_GPIO_PIN_COUNT) return false;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  if (pin >= 22 && pin <= 25) return false;   // ESP32-S3 没有 GPIO22~25
#endif
  return true;
#else
  return pin >= 0;
#endif
}

/**
 * @brief 引脚是否被片内 Flash / PSRAM 占用（绝对不能当普通 IO 用）
 *
 * 经典 ESP32：GPIO6~11 是 SPI Flash（CLK/D0~D3/CMD），把其中任意一个
 *   配成 GPIO/PWM 后 CPU 立刻无法取指 → 死机 → 看门狗复位。
 * ESP32-S3  ：GPIO26~32 是 Flash，GPIO33~37 是 Octal PSRAM。
 *
 * 这就是「S3 板型跑在经典 ESP32 上」时，电机脚 6、I2C 脚 8/9、ELRS 脚 11
 * 一碰就重启的根本原因。
 */
static inline bool pinIsSystemBus(int pin) {
#if defined(CONFIG_IDF_TARGET_ESP32) && !defined(CONFIG_IDF_TARGET_ESP32S2) && \
    !defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(CONFIG_IDF_TARGET_ESP32C3)
  if (pin >= 6 && pin <= 11) return true;    // 经典 ESP32：SPI Flash
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
  if (pin >= 26 && pin <= 37) return true;   // S3：Flash + Octal PSRAM
#endif
  return false;
}

/**
 * @brief 引脚能否作为输出
 *
 * 经典 ESP32 的 GPIO34~39 是「仅输入」脚，pinMode(OUTPUT) 无效，
 * 用来驱动 LED/蜂鸣器会静默失败，因此单独判断。
 *
 * @param pin 引脚号
 * @return true 表示可配置为输出
 */
static inline bool pinCanOutput(int pin) {
  if (!pinExists(pin)) return false;
  if (pinIsSystemBus(pin)) return false;
#if defined(CONFIG_IDF_TARGET_ESP32) && !defined(CONFIG_IDF_TARGET_ESP32S2) && \
    !defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(CONFIG_IDF_TARGET_ESP32C3)
  if (pin >= 34 && pin <= 39) return false;   // 经典 ESP32：仅输入
#endif
  return true;
}

// ============================================================================
//把（#include "drone_pid.h"从文件开头（#include "config.h" 之后）
//移动到 clampf 等工具函数定义之后。否则可能提示编译错误！
//头文件依赖管理的基本准则：被依赖的定义应该放在依赖者之前。
// ============================================================================
#include "drone_pid.h"

// 前向声明（避免循环依赖，实际定义在其他文件或本文件后面）
class AsyncWebSocketClient;
class AsyncWebSocket;

// ============================================================================
// 第一部分：基础数据结构（原有注释完整保留）
// ============================================================================

/**
 * @brief 遥控指令结构体（从网页或接收机传来的控制量）
 */
struct RcCommand {
  float throttle;      // 油门：0 ~ 1，0 为最底，1 为最顶
  float roll;          // 横滚：-1 ~ 1，-1 左倾，1 右倾
  float pitch;         // 俯仰：-1 ~ 1，-1 抬头，1 低头
  float yaw;           // 偏航：-1 ~ 1，-1 左转，1 右转
  bool arm_request;    // 解锁请求（true 请求解锁，false 请求上锁）
  uint32_t last_ms;    // 最后收到指令的时间戳（毫秒）
};

/**
 * @brief IMU 原始数据样本（加速度计和陀螺仪）
 */
struct ImuSample {
  float ax_g;          // X 轴加速度（g）
  float ay_g;          // Y 轴加速度（g）
  float az_g;          // Z 轴加速度（g）
  float gx_dps;        // X 轴角速度（度/秒）
  float gy_dps;        // Y 轴角速度（度/秒）
  float gz_dps;        // Z 轴角速度（度/秒）
};

/**
 * @brief IMU 轴映射（运行时可按「总线 + 芯片指纹」覆盖编译期默认值）
 *
 * 为什么不能只靠编译期宏：国产 6050 克隆片的 WHO_AM_I 会报 0x70（照 6500 抄的
 * 身份值），与真 6500 指纹完全相同，但坐标系是 6050 式的。好在火龙果 2.0 的
 * 6050 排母走 I2C、6500/9250 插座走 SPI，插座本身就是可靠区分器。
 */
struct ImuAxisMap {
  bool swap_xy;
  bool flip_x;
  bool flip_y;
  bool flip_z;
  bool flip_gz;
};

/**
 * @brief 运行时配置（从网页可调节的参数）
 */
struct RuntimeConfig {
  float max_angle_deg;         // 最大倾斜角度（度）
  float max_yaw_rate_dps;      // 最大偏航角速度（度/秒）
  float tilt_disarm_deg;       // 超过此角度自动上锁（度）
  uint32_t cmd_timeout_ms;     // 遥控指令超时时间（毫秒）
  uint32_t telem_period_ms;    // 遥测数据发送周期（毫秒）
  float torque_scale_min;      // 最小扭矩缩放系数（低油门时）
  float torque_scale_slope;    // 扭矩缩放系数随油门的斜率
  uint8_t rc_priority;         // 控制优先级：0=实体遥控优先（默认），1=网页遥控优先
  uint8_t debug_mode;          // 调试模式：1=禁用锁定（跳过解锁检查与自动上锁），0=正常（默认）
};

/**
 * @brief PID 三参数组
 */
struct PidTriplet {
  float kp;            // 比例系数
  float ki;            // 积分系数
  float kd;            // 微分系数
};

/**
 * @brief 飞控 PID 调参组（角度环、角速率环、偏航环）
 */
struct Tunings {
  PidTriplet angle;    // 角度环 PID（横滚/俯仰）
  PidTriplet rate;     // 角速率环 PID（横滚/俯仰）
  PidTriplet yaw;      // 偏航角速率 PID
};

/**
 * @brief 电机测试状态（用于 Web 界面控制单个电机转动）
 */
struct MotorTestState {
  bool active;         // 电机测试是否激活
  uint8_t index;       // 电机索引 0~3
  float throttle;      // 测试油门（0 ~ 0.2）
  uint32_t until_ms;   // 测试结束时间戳（毫秒）
};

/**
 * @brief 新板扩展传感器状态（MS5611 / QMC5883L / VL53L1X / PMW3901）
 *        定义在 sensors.ino；遥测、定高、Web 界面都读取它。
 */
struct SensorState {
  bool baro_ok;          // 气压计可用
  bool mag_ok;           // 磁罗盘可用
  bool tof_ok;           // 激光测距可用
  bool flow_ok;          // 光流可用
  bool ext_rc_ok;        // 实体遥控接收机可用（最近收到过有效帧）
  float baro_alt_m;      // 气压相对高度（米，已低通）
  float baro_temp_c;     // 气压计温度（℃）
  float tof_m;           // 激光测距（米）
  float mag_heading_deg; // 磁航向（度，0~360，已做倾斜补偿）
  float flow_vx_ms;      // 光流估计水平速度（米/秒，机体系 X 前）
  float flow_vy_ms;      // 光流估计水平速度（米/秒，机体系 Y 右）
  float flow_quality;    // 光流质量（0~255）
  uint32_t alt_update_ms;// 高度源最近一次更新的时间戳

  // ---- 调试用原始值（CLI 的 baro/mag/flow 命令会打印） ----
  float baro_pressure_pa;   // 气压原始压力（Pa）
  int16_t mag_x, mag_y, mag_z;  // 磁罗盘原始计数
  int16_t flow_dx, flow_dy;     // 光流原始位移计数
};


// ============================================================================
// 第三部分：全局枚举定义

// ============================================================
// 音效模式枚举
// ============================================================
/**
 * @brief 蜂鸣器音效枚举
 */
enum BuzzerPattern : uint8_t {
  BUZ_SILENT = 0,            // 静音
  BUZ_SHORT_BEEP,            // 短鸣 100ms
  BUZ_LONG_BEEP,             // 长鸣 400ms
  BUZ_QUICK_TICK,            // 快速滴答（解锁等待）
  BUZ_FAST_ALARM,            // 急促报警（故障）
  BUZ_DOUBLE_BEEP,           // 两短鸣（陀螺仪校准完成）
  BUZ_TRIPLE_BEEP,           // 三短鸣（水平校准完成）
  BUZ_POWER_ON,              // 上电鸣 200ms
  BUZ_READY,                 // 就绪鸣 100ms
  BUZ_MOTOR_TEST,            // 电机测试提示 50ms
  BUZ_KILL,                  // 紧急停止：长100ms + 短100ms
  BUZ_TAKEOFF,               // 起飞音效：重复多次双短鸣
  BUZ_VOLT_ALERT_SLOW,       // 慢速电压报警（周期1s）
  BUZ_VOLT_ALERT_MED,        // 中速电压报警（周期0.5s）
  BUZ_VOLT_ALERT_FAST        // 快速电压报警（周期0.2s）
};

/**
 * @brief 故障保护原因（用于记录上次故障类型）
 */
enum FailSafeReason : uint8_t {
  FS_NONE = 0,               // 无故障
  FS_CMD_TIMEOUT = 1,        // 遥控指令超时
  FS_WS_DISCONNECT = 2,      // WebSocket 断开
  FS_IMU_FAIL = 3,           // IMU 失效
  FS_TILT_LIMIT = 4,         // 倾斜角度超限
  FS_DT_LIMIT = 5,           // 控制循环时间超限
  FS_KILL = 6,               // 紧急停止（KILL 命令）
  FS_MANUAL = 7,             // 手动上锁
  FS_MOTOR_FAIL = 8          // 电机硬件故障
};

/**
 * @brief 校准请求类型
 */
enum CalRequest : uint8_t {
  CAL_REQ_NONE = 0,          // 无请求
  CAL_REQ_LEVEL = 1,         // 请求水平校准
  CAL_REQ_GYRO = 2           // 请求陀螺仪校准
};

/**
 * @brief 校准状态
 */
enum CalState : uint8_t {
  CAL_STATE_IDLE = 0,        // 空闲
  CAL_STATE_LEVEL = 1,       // 水平校准中
  CAL_STATE_GYRO = 2,        // 陀螺仪校准中
  CAL_STATE_FAIL = 3         // 校准失败
};

/**
 * @brief 当前控制来源（实体遥控与网页遥控冲突时由优先级仲裁决定）
 */
enum RcSource : uint8_t {
  RC_SRC_NONE = 0,           // 无有效控制源
  RC_SRC_WEB = 1,            // 网页遥控
  RC_SRC_EXT = 2             // 实体遥控接收机（ELRS CRSF）
};

// ============================================================================
// 第四部分：跨模块函数声明
// ============================================================
// 电机相关全局变量（定义在 hardware.ino）
// ============================================================
extern float g_motor_last[4];
extern MotorTestState g_motor_test;
extern portMUX_TYPE g_motorTestMux;
extern bool g_motor_fault;

// ----------------------------- 故障保护模块相关全局变量（定义在 failsafe.ino） -----------------------------
extern bool g_armed;
extern bool g_arm_inhibit;
extern uint32_t g_arm_hold_start_ms;
extern uint8_t g_last_fs;
extern volatile bool g_kill_pending;
extern volatile uint8_t g_kill_reason;
extern portMUX_TYPE g_killMux;
// 解锁保持锁：CLI / 网页按钮 / 内八手势解锁成功后置 true，让「解锁通道回到低位」不再立刻上锁
// （物理开关解锁时不置位，拨回低位仍然立即上锁——两种习惯都照顾到）
extern bool g_arm_latch;
// 网页 ARM 按钮的跨任务请求：0=无 1=解锁 2=上锁，由控制循环取走处理（WebSocket 跑在另一个任务里）
extern volatile uint8_t g_web_arm_cmd;

// ----------------------------- 主文件中需要被故障保护模块访问的变量（去掉 static 后声明） -----------------------------
extern bool g_takeoff_sounded;
extern float g_roll_deg, g_pitch_deg;
extern float g_yaw_deg;   // 偏航角（若后续模块需要）

// 状态消息和校准状态（被 telemetry 和主文件使用）
extern char g_status_msg[96];
extern uint8_t g_cal_state;

// ----------------------------- 硬件模块（led, buzzer, motor, imu） -----------------------------
// 注意：这些函数实现在 hardware.ino 中，为普通外部函数（无 static）
void ledInit();
void ledUpdate();

void buzzerInit();
void buzzerUpdate();
void buzzerPlay(BuzzerPattern pattern);
void setBuzzerMute(bool mute);
bool isBuzzerMuted();
void setTakeoffRepeat(uint8_t times);
uint8_t getTakeoffRepeat();
void buzzerStopLoop();

bool motorInit();
bool motorsOutputReady();   // 电机输出是否可用（LEDC 绑定成功且未被禁用）
void motorsWriteAll(float m0, float m1, float m2, float m3);
bool startMotorTest(uint8_t index, float throttle, uint32_t duration_ms);
void stopMotorTest();
bool getMotorTestState(MotorTestState *out);
/** IMU 是否正占用全局 SPI 对象（光流复用 SPI 前必须先问一句） */
bool imuUsesSpiBus();
bool imuReinit();

// ----------------------------- WebSocket 对象（定义在主文件） -----------------------------
extern AsyncWebSocket g_ws;
// WebSocket 连接标志（定义在主文件）
extern bool g_websocket_connected;

// ----------------------------- 参数存储模块（定义在 storage.ino） -----------------------------
extern RuntimeConfig g_config;
extern Tunings g_tunings;
extern float g_level_roll_offset_deg;
extern float g_level_pitch_offset_deg;
extern float g_level_yaw_offset_deg;
extern volatile bool g_tunings_dirty;
extern portMUX_TYPE g_cfgMux;
extern FilterMode g_filter_mode;

void loadTunings();
void saveTunings();

// ----------------------------- 控制算法模块（实现在 control.ino） -----------------------------
extern Pid g_roll_angle_pid, g_pitch_angle_pid;
extern Pid g_roll_rate_pid, g_pitch_rate_pid, g_yaw_rate_pid;

void resetAllPid();
void applyTunings(const Tunings &t);
void applyTuningsIfDirty();
// runControlLoop 未实现，预留接口
static void runControlLoop(float dt, const ImuSample &imu, const RcCommand &rc,
                    const RuntimeConfig &cfg, float roll_deg, float pitch_deg,
                    float *motor_out);

// ----------------------------- 故障保护模块（实现在 failsafe.ino） -----------------------------
void disarmNow(uint8_t reason);
void requestKill(uint8_t reason);
void updateArmingState(const RcCommand &rc, uint32_t now_ms);
bool canArm(const RcCommand &rc);
const char *armBlockReason(const RcCommand &rc);   // 解不了锁的人话原因
bool forceArmNow(const char *why);                 // 强制解锁（绕过 canArm/inhibit，CLI 用）
void forceDisarmNow(const char *why);              // 强制上锁（台架一键停机）
bool armSwitchLowSeen();                           // 上电后解锁开关是否曾在低位（时序锁诊断）
void armCscStatus();                               // 打印内八/外八手势的实时判定（CLI `csc`）

// ----------------------------- 遥控指令模块（实现在 rc.ino） -----------------------------
extern RcCommand g_rc;
extern portMUX_TYPE g_rcMux;
RcCommand getRcCommand();
void setRcCommand(float throttle, float roll, float pitch, float yaw, bool arm_request);

// ----------------------------- 新板扩展传感器（实现在 sensors.ino） -----------------------------
extern SensorState g_sensors;
extern volatile bool g_baro_cal_request; // 气压零位校准请求（Web 线程置位，主循环消费）
void sensorsBegin();                 // 初始化 MS5611 / QMC5883L / VL53L1X / PMW3901
void sensorsUpdate();                // 主循环调用（非阻塞、限频轮询）
void sensorsResetBaroBaseline();     // 把当前气压高度重新标定为 0 米
void tofProbe();                     // 激光体检：4 组「总线 × 引脚」扫描 0x29 并试测距
void flowProbe();                    // 光流体检：4 组 SPI 参数试探 PMW3901 的 ID

// ----------------------------- 外部实体遥控（实现在 rc_ext.ino） -----------------------------
extern RcCommand g_rc_ext;           // 实体遥控解析出的指令
extern portMUX_TYPE g_rcExtMux;      // 保护 g_rc_ext
extern volatile RcSource g_rc_source;// 当前仲裁后的控制来源（供遥测显示）
void rcExtBegin();                   // 初始化实体遥控串口（CRSF/SBUS 自动识别）
void rcExtUpdate();                  // 主循环调用（非阻塞解析 + 协议探测）
bool rcExtActive();                  // 最近是否有有效实体遥控帧
uint8_t rcExtProtocolActive();       // 当前协议：0=未识别/未接 1=CRSF 2=SBUS
const char *rcExtProtocolName();     // 协议名字（"CRSF"/"SBUS"/"none"/"off"）
uint32_t rcExtFrameCount();          // 已收到的有效帧数（CLI 调试用）
void rcExtProbe(int pin_override);                   // 输入体检（CLI `rc probe`）：引脚电平采样 + 逐参数试收字节

// ----------------------------- 气压/激光定高（实现在 alt_hold.ino） -----------------------------
bool altHoldEngaged();               // 当前是否处于定高
bool altHoldSensorOk();              // 是否有可用高度源
bool altHoldRequest(bool on);        // 请求开启/关闭定高（来自 Web），返回是否受理
void altHoldReset();                 // 静默复位定高状态（上锁时调用）
void altHoldUpdate(float dt, const RcCommand &rc); // 每个控制周期调用
float altHoldThrottle();             // 定高控制器输出的油门（0~1）
// 定高增益（运行时可调，默认值见 config.h；save 后写入 NVS）
extern float g_ah_kp, g_ah_ki, g_ah_kd, g_ah_max_corr;

// ----------------------------- 串口 CLI（实现在 cli.ino） -----------------------------
// 帮助表条目：必须放在头文件里，否则 Arduino 自动生成的函数原型会插到
// cli.ino 的结构体定义之前，导致 "'CliHelpEntry' does not name a type"。
struct CliHelpEntry {
  const char *name;     // 查找名（大写）
  const char *alias;    // 第二查找名（大写，可为 ""）
  const char *display;  // 显示名（小写，可含多个）
  const char *group;    // 分组；空串表示不在总览里列出
  const char *brief;    // 总览里的一句话
  const char *detail;   // 详情（以"用法："开头，多行用 \n）
};

extern volatile bool g_cli_arm_request;     // CLI 按住的解锁请求（与遥控 arm_request 取或）
extern volatile bool g_loop_timing_reset;   // 阻塞操作后请求主循环重同步时基
extern volatile float g_control_dt;         // 最近一次控制周期（秒）
void cliInit();                             // 初始化（setup 调用一次）
void cliUpdate();                           // 主循环调用（非阻塞逐字符解析）

// ----------------------------- 调试 / 诊断设施（供 CLI 使用） -----------------------------
extern ImuSample g_last_imu;                // 最近一次 IMU 样本（主文件更新）
extern volatile uint32_t g_imu_last_ok_ms;  // 最近一次成功读取 IMU 的时刻（毫秒，主文件更新）
/** IMU 轴映射（定义在 hardware.ino，初值取编译期宏，探测成功后按总线覆盖） */
extern ImuAxisMap g_imuAxis;
/**
 * @brief 按「探测总线 + WHO_AM_I」覆盖 IMU 轴映射
 * @param who      探测到的 WHO_AM_I
 * @param from_spi true=从 SPI 座探测到；false=从 I2C 排母探测到
 * @return true=命中已知组合；false=未知指纹，保留编译期默认值
 */
bool imuApplyAxisMap(uint8_t who, bool from_spi);
extern char g_last_telemetry_json[768];     // 最近一次发出的遥测 JSON（telemetry.ino 更新）
extern volatile float g_dt_min, g_dt_max, g_dt_sum;  // 控制周期统计（秒）
extern volatile uint32_t g_loop_count;      // 控制循环计数
void resetAttitudeEstimate();               // 用当前加速度重新对准姿态（需上锁）
void resetParametersToDefaults();           // 参数恢复默认值并保存（需上锁）
uint8_t voltageAlertLevel();                // 当前电压告警等级（0~3）
const char* resetReasonName(uint8_t reason); // 复位原因中文名（启动日志 / CLI sys）
void i2cScanPrint();                        // 扫描并打印 I2C0/I2C1 设备（启动失败自检 + CLI i2c）
bool rcExtGetChannels(uint16_t *out, uint8_t n); // 读取 ELRS 原始通道（μs）
uint32_t wsControllerId();                  // 当前网页控制者的客户端 id（0=无）

// 事件日志（实现在 log.ino）：由 setStatusMsg() 自动记录，串口 log 命令查看
void logEvent(const char *msg);
void logEventClear();
uint8_t logEventCount();
bool logEventGet(uint8_t order, uint32_t *ms, char *msg, size_t n);  // order=0 为最旧

// ----------------------------- 配置/PID 应用（WebSocket 与 CLI 共用，实现在 rc.ino） -----------------------------
bool applyConfigValue(const char *key, const char *val_s);   // 返回 key 是否合法
bool applyPidTuning(const char *tag, float kp, float ki, float kd); // 返回 tag 是否合法

// ----------------------------- 遥测数据发送（实现在 telemetry.ino） -----------------------------
extern uint32_t g_last_telem_ms;
void sendTelemetry(float dt, const RcCommand &rc, uint32_t cmd_age_ms, const RuntimeConfig &cfg);

// ----------------------------- WebSocket 命令处理（实现在 rc.ino）-----------------------------
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len);

// ----------------------------- 主文件辅助函数（部分已拆分，仍在主文件中） -----------------------------
void setStatusMsg(const char *msg);
void setStatusMsgFs(uint8_t reason);
// 电池电压读取（被遥测模块调用）
float readVbatt();
// 遥测模块用到的函数
const char* calStateLabel(uint8_t state);
const char* failSafeLabel(uint8_t reason);
const char* motorIndexLabel(uint8_t index);
// 校准请求函数,（改为非 static 声明）
void requestCalibration(uint8_t req);
// 以下仍保持 static（实现仍在主文件）
static uint8_t takeCalibrationRequest();
static void setCalState(uint8_t state, uint32_t hold_ms);
static void updateCalState(uint32_t now_ms);
static void updateVoltageAlert();
static void applyVoltageLed();

#endif // DRONE_TYPES_H_