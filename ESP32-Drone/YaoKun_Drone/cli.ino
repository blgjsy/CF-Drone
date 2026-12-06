/**
 * @file cli.ino
 * @brief 串口命令行接口（Serial CLI）—— 参考 flix 的 console.ino 实现，中文输出
 *
 * 目标：不连 WiFi、不开网页，也能完成装机调试、参数调整、传感器排查和故障定位。
 *
 * 设计要点：
 *   1. **非阻塞**：每次 loop() 最多消费 32 字节，逐字符组行，遇到 \r 或 \n 才执行命令，
 *      不会因为等待输入而拖慢 500 Hz 控制循环。
 *   2. **安全**：所有命令都走原有安全路径——
 *      - `arm` 只是「按住解锁请求」，真正的解锁仍由 updateArmingState() 做全部检查 + 500 ms 保持；
 *      - `save` / `cal` / `mt` / `preset` / `reset` 在已解锁时拒绝执行；
 *      - `kill` 复用紧急停止通道。
 *   3. **复用**：配置/PID 修改与 WebSocket 共用 applyConfigValue() / applyPidTuning()，
 *      不会出现「网页能改、串口不能改」或两套逻辑不一致。
 *   4. **时基重同步**：执行可能阻塞的命令（NVS 保存、校准）后请求主循环重同步时基，
 *      避免下一次 dt 变大被误判为 DT_LIMIT 故障。
 *   5. **事件日志**：setStatusMsg() 的每条消息都会进 log.ino 的环形缓冲，`log` 命令可回看。
 *
 * 用法：串口 115200 8N1，输入 help 查看命令。
 *
 * @brief 淘宝店: 耀坤智联 https://shop35432590.taobao.com/
 * @brief 哔哩哔哩B站：耀坤智联 ；
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 */

#include "drone_types.h"
#include "config.h"
#include "drone_led.h"      // LedMode / g_led_mode
#include "drone_imu.h"      // isImuStationary()
#include <ctype.h>
#include <string.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_system.h>
#include <ESPAsyncWebServer.h>   // AsyncWebSocket 完整定义（g_ws.count()）
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ── 输出重定向 ─────────────────────────────────────────────────────────────
// 默认写串口；ESP-NOW 远程 CLI（espnow_link.cpp 的 0x40 处理）会把 g_cli_out
// 临时指到捕获缓冲，执行完再换回来。这样远程和本地的输出是同一份代码生成的，
// 不会出现「串口有、远程没有」或两边格式不一致。
Print* g_cli_out = &Serial;
#define CLI (*g_cli_out)

// CLI 持有的解锁请求：与遥控 arm_request 取「或」，交给原有解锁状态机做安全检查
volatile bool g_cli_arm_request = false;

// ============================================================================
// 行缓冲
// ============================================================================
static char s_cli_line[128];
static uint8_t s_cli_len = 0;
static bool s_cli_skip_lf = false;   // 处理 \r\n 时避免执行两次

// ============================================================================
// 启动横幅与帮助
// ============================================================================
static const char kMotd[] =
  "\n"
  "        _\n"
  "       / \\       耀坤飞控 · YaoKun Drone\n"
  "      /___\\      串口命令行接口 (CLI)\n"
  "     |     |     固件 " FK_ID_VERSION "\n"
  "\n"
  "  原作者：耀坤智联 YaoKunS   https://github.com/YaoKunS/ESP32-Drone\n"
  "  改版  ：https://github.com/blgjsy/CF-Drone\n"
  "  提示  ：help 查看命令总览，help <命令> 查看单条详情；参数修改后记得 save\n";

// ---------------------------------------------------------------------------
// 帮助表：每条命令的用法与详细说明
//   struct CliHelpEntry 定义在 drone_types.h（必须早于自动生成的函数原型）
//   group 为空表示不在总览里列出（仍可用 help <name> 查到）
// ---------------------------------------------------------------------------

// 单电机测试的共用详情（mfl/mfr/mrr/mrl 四个名字共享一段文字）
static const char kHelpMotorDetail[] =
  "用法：mfl [油门] [毫秒]\n"
  "      mfr / mrr / mrl 同理\n"
  "\n"
  "测试单个电机：mfl=左前(0)、mfr=右前(1)、mrr=右后(2)、mrl=左后(3)。\n"
  "默认油门 0.15、时长 1500 ms；需上锁，测试前请拆桨。\n"
  "\n"
  "示例：mfl\n"
  "      mfr 0.1 800";

static const CliHelpEntry kCliHelp[] = {
  // ---------------- 信息 ----------------
  {"HELP", "?", "help / ?", "信息", "显示命令总览；help <命令> 查看详情",
   "用法：help [命令|all]\n"
   "\n"
   "  help            命令总览（按功能分组）\n"
   "  help pid        查看 pid 命令的详细说明\n"
   "  help all        打印全部命令详情\n"
   "\n"
   "help 与 ? 等效；启动横幅用 motd 查看。"},

  {"MOTD", "", "motd", "信息", "显示启动横幅（原作者 / 改版仓库 / 版本）",
   "用法：motd\n"
   "\n"
   "打印开机横幅：原作者耀坤智联、改版仓库地址、固件版本。"},

  {"VER", "", "ver", "信息", "固件版本与身份信息",
   "用法：ver\n"
   "\n"
   "显示产品名、固件版本、编译时间、源码基线日期、作者与仓库地址。"},

  {"STATUS", "ST", "status / st", "信息", "飞控状态总览",
   "用法：status\n"
   "\n"
   "一次显示：解锁状态、姿态、角速度、遥控来源与杆量、控制周期、\n"
   "电池电压、定高状态、故障原因、电机输出、状态消息。\n"
   "\n"
   "排查问题的第一条命令。"},

  {"ATT", "", "att", "信息", "姿态与角速度",
   "用法：att\n"
   "\n"
   "显示欧拉角（横滚/俯仰/偏航）、三轴角速度、当前姿态滤波器。"},

  {"IMU", "", "imu", "信息", "IMU 原始数据与滤波器",
   "用法：imu\n"
   "      imu raw\n"
   "      imu reset\n"
   "\n"
   "无参数：显示加速度(g)与模长、角速度(°/s)、姿态、滤波器模式、静止判断。\n"
   "        加速度模长应接近 1.000；明显偏离说明传感器松动或量程配置有误。\n"
   "raw    ：转储芯片寄存器（WHO_AM_I / PWR_MGMT_1 / PWR_MGMT_2 / 配置寄存器）与\n"
   "         0x3B 起的原始 int16 —— 用于判断「加速度恒为 0」是轴被禁用、芯片在\n"
   "         睡眠、还是 SPI 突发读取有问题。\n"
   "reset  ：重新初始化 IMU（重写配置寄存器 + 重做静止零偏校准），用于「数据卡住不\n"
   "         再变化 / 角速度恒为 0」这类芯片异常态，不必断电重启。执行时保持静止。"},

  {"SENSORS", "SEN", "sensors / sen", "信息", "传感器总览（新板五项）",
   "用法：sensors\n"
   "\n"
   "显示 MS5611 / VL53L1X / QMC5883L / PMW3901 / ELRS 的在线状态与关键读数，\n"
   "并给出当前使用的高度源（激光 / 气压 / 无）。"},

  {"BARO", "", "baro", "信息", "气压计读数 / 重新标定零高度",
   "用法：baro\n"
   "      baro reset\n"
   "\n"
   "无参数：显示压力(Pa)、温度(℃)、相对高度(m)。\n"
   "reset  ：把当前位置重新标定为 0 米（气压零位校准）。"},

  {"MAG", "", "mag", "信息", "磁罗盘原始值与航向",
   "用法：mag\n"
   "\n"
   "显示 QMC5883L 原始三轴计数与倾斜补偿后的航向角。\n"
   "硬磁偏置在 sensors.ino 的 kMagOffX/Y/Z 调整。"},

  {"TOF", "", "tof", "信息", "激光测距 / 总线与引脚体检",
   "用法：tof\n"
   "      tof probe\n"
   "\n"
   "无参数：显示 VL53L1X 距离，以及当前是否被定高采用（低于 2 m 时优先）。\n"
   "probe  ：体检——把 4 组「I2C 总线 × 引脚」组合各扫一遍地址，命中 0x29 时\n"
   "         直接试初始化+测距，能区分「模块没插/没供电」与「插在别的座上」。"},

  {"FLOW", "", "flow", "信息", "光流计数与速度 / SPI 体检",
   "用法：flow\n"
   "      flow probe\n"
   "\n"
   "无参数：显示 PMW3901 原始位移计数、质量、估计水平速度。\n"
   "        比例系数 kFlowRadPerCount 需按实物标定。\n"
   "probe  ：体检——用 2/1/4/8 MHz 四组 SPI 参数各读一次芯片 ID 与运动寄存器，\n"
   "         四行全是 0x00/0xFF 说明模块根本没应答（没插、没供电、CS/MISO 错）。"},

  {"RC", "", "rc", "信息", "遥控来源与杆量 / 原始通道 / 输入体检",
   "用法：rc\n"
   "      rc raw\n"
   "      rc probe [引脚]"
   "\n"
   "无参数：仲裁后的控制来源、杆量、解锁请求、优先级、实体遥控在线状态。\n"
   "raw    ：打印 16 个原始通道（μs）与当前识别的协议（CRSF / SBUS）。\n"
   "probe  ：输入体检——先采样指定引脚（默认 GPIO4）200 ms 的电平翻转次数（判断线上有"
   "         没有数据），再用 6 组串口参数各收 400 ms，报告字节数与首字节。阻塞约 3 秒。"
   "         怀疑丝印与厂家引脚表不符时，可传别的引脚（如 rc probe 1）扫一遍。\n\n"
   "实体遥控走 GPIO4，上电自动轮流识别 CRSF(420k/8N1) → SBUS(100k/8E2/反相)\n"
   "→ SBUS(100k/8E2/非反相)；协议名一直是 none 说明三组参数都没解出帧，\n"
   "先打 rc probe 分清是「接线没数据」还是「解码参数不对」。"},

  {"PW", "", "pw", "信息", "电池电压与告警等级",
   "用法：pw\n"
   "\n"
   "显示电池电压与电压告警等级（正常 / 低 / 严重 / 危急）。"},

  {"LED", "", "led", "信息", "LED 模式与电压告警",
   "用法：led\n"
   "\n"
   "显示当前 LED 模式编号（启动/上锁/解锁等待/飞行/故障）与电压告警等级。"},

  {"TIME", "", "time", "信息", "运行时间与控制周期统计",
   "用法：time\n"
   "\n"
   "显示运行时间、当前控制周期与频率、周期最小值/最大值/平均值、\n"
   "控制循环计数、CPU 主频。"},

  {"SYS", "", "sys", "信息", "系统信息与任务表",
   "用法：sys\n"
   "\n"
   "显示芯片型号/修订/核心数、温度、堆内存（总/空闲/最低）、PSRAM、\n"
   "运行时间、上次复位原因、编译时间，以及 FreeRTOS 任务表\n"
   "（编号/任务名/最小栈/优先级/核心/CPU%）。"},

  {"WEB", "", "web", "信息", "网页与 WiFi 服务状态",
   "用法：web\n"
   "\n"
   "显示热点、IP、接入设备数、WebSocket 客户端数、当前网页控制者。"},

  {"WIFI", "", "wifi", "信息", "WiFi 详细参数",
   "用法：wifi\n"
   "\n"
   "显示热点名称/密码、IP、MAC、信道、接入设备数。"},

  {"ESPNOW", "", "espnow", "信息", "ESP-NOW 链路状态",
   "用法：espnow\n"
   "\n"
   "显示配对状态、对端 MAC、密钥指纹、收发帧数与最近错误。\n"
   "第一次配对只能在电脑串口命令行做：pair start / pair confirm\n"
   "（配对会记住电脑这一端的 MAC，之后改参数/解锁才放行）。"},

  {"KEY", "", "key", "设置", "设置 ESP-NOW 链路密钥",
   "用法：key <口令>\n"
   "      key 0123456789abcdef0123456789abcdef（32 位十六进制）\n"
   "\n"
   "改完立即写进 NVS，两端密钥必须一致，否则校验不过、配对会一直失败。\n"
   "建议从电脑端向导「同步密钥」发起，它会同时改电脑和无人机两边。"},

  {"TELEM", "", "telem", "信息", "最近一次遥测 JSON",
   "用法：telem\n"
   "\n"
   "原样打印最近一次发给网页的 JSON，调前端时用来与网页显示对照。"},

  {"LOG", "", "log", "信息", "事件日志",
   "用法：log\n"
   "      log clear\n"
   "\n"
   "显示最近 32 条状态事件（解锁/上锁、故障、校准、定高、传感器缺失等），\n"
   "带毫秒时间戳；连续相同的消息自动去重。\n"
   "log clear 清空日志。"},

  {"DUMP", "", "dump", "信息", "一次性打印全部调试信息",
   "用法：dump\n"
   "\n"
   "依次执行 status + sensors + rc + cfg + pid + time，方便截图求助。"},

  // ---------------- 参数 ----------------
  {"CFG", "P", "cfg / p", "参数", "显示全部运行时参数",
   "用法：cfg\n"
   "      p\n"
   "      p <KEY>\n"
   "\n"
   "不带参数列出全部参数；p <KEY> 只显示一项。\n"
   "\n"
   "可用键：MAX_ANGLE MAX_YAW_RATE TILT_DISARM CMD_TIMEOUT TELEM_MS\n"
   "        TORQUE_MIN TORQUE_SLOPE RC_PRIORITY DEBUG IMU_FILTER\n"
   "        AH_KP AH_KI AH_KD AH_MAX_CORR"},

  {"SET", "", "set", "参数", "修改运行时参数（需 save 持久化）",
   "用法：set <KEY> <VALUE>\n"
   "      p <KEY> <VALUE>\n"
   "\n"
   "两种写法等效，立即生效但不写 NVS；要持久化再执行 save。\n"
   "\n"
   "示例：set MAX_ANGLE 30\n"
   "      p AH_KP 0.8"},

  {"PID", "", "pid", "参数", "查看 / 修改 PID 参数",
   "用法：pid\n"
   "      pid <TAG> <kp> <ki> <kd>\n"
   "\n"
   "TAG：ANGLE（角度环）、RATE（角速率环）、YAW（偏航角速率）。\n"
   "不带参数显示全部；带参数立即生效并复位积分，save 持久化。\n"
   "\n"
   "示例：pid RATE 0.025 0 0.0002"},

  {"SAVE", "", "save", "参数", "保存参数到 NVS（需上锁）",
   "用法：save\n"
   "\n"
   "把运行时参数、PID、定高增益、水平校准偏置、蜂鸣器设置写入 NVS。\n"
   "已解锁时拒绝执行（避免飞行中写 Flash 导致卡顿）。"},

  {"PRESET", "", "preset", "参数", "参数恢复默认值并保存（需上锁）",
   "用法：preset\n"
   "\n"
   "把运行时配置、PID、定高增益、滤波器模式恢复为出厂默认并保存。\n"
   "水平校准偏置与蜂鸣器设置保持不变。需上锁。"},

  // ---------------- 操作 ----------------
  {"CAL", "", "cal", "操作", "水平 / 陀螺仪 / 气压零位校准（需上锁）",
   "用法：cal level|gyro|baro\n"
   "\n"
   "level：水平校准（保持静止水平，把当前姿态记为水平）\n"
   "gyro ：陀螺仪零偏校准（约 1 秒，保持静止）\n"
   "baro ：气压零位校准（当前位置记为 0 米）\n"
   "\n"
   "均需上锁。"},

  {"AH", "", "ah", "操作", "定高开关 / 查询",
   "用法：ah\n"
   "      ah on\n"
   "      ah off\n"
   "\n"
   "无参数：显示定高状态、高度源、输出油门。\n"
   "on/off：开关定高，需已解锁且在空中（地面会被拒绝）。\n"
   "抢杆、高度源丢失、上锁都会自动退出定高。"},

  {"RCP", "", "rcp", "操作", "遥控优先级（实体 / 网页）",
   "用法：rcp\n"
   "      rcp 0\n"
   "      rcp 1\n"
   "\n"
   "0 = 实体遥控优先（默认），1 = 网页遥控优先。\n"
   "立即生效，save 持久化。"},

  {"MT", "", "mt", "操作", "电机测试（需上锁）",
   "用法：mt <0-3> <油门> <毫秒>\n"
   "      mt stop\n"
   "\n"
   "编号 0=左前 1=右前 2=右后 3=左后；油门 0~0.2，时长 50~2000 ms。\n"
   "需上锁，测试前请拆桨。\n"
   "\n"
   "示例：mt 0 0.1 1000"},

  {"MFL", "", "mfl / mfr / mrr / mrl", "操作", "单电机测试（需上锁）",
   kHelpMotorDetail},
  {"MFR", "", "mfr", "", "右前电机测试", kHelpMotorDetail},
  {"MRR", "", "mrr", "", "右后电机测试", kHelpMotorDetail},
  {"MRL", "", "mrl", "", "左后电机测试", kHelpMotorDetail},

  {"MOT", "", "mot", "操作", "电机输出与测试状态",
   "用法：mot\n"
   "\n"
   "显示四路电机归一化输出与当前电机测试状态。"},

  {"BUZZER", "", "buzzer", "操作", "蜂鸣器静音",
   "用法：buzzer\n"
   "      buzzer mute\n"
   "      buzzer unmute\n"
   "\n"
   "无参数显示当前状态；静音设置会保存到 NVS。"},

  {"TO", "", "to", "操作", "起飞音效重复次数",
   "用法：to <1-10>\n"
   "\n"
   "设置首次推油门时起飞音效的重复次数，自动保存。"},

  {"ARM", "DISARM", "arm / disarm", "操作", "强制解锁 / 强制上锁（直接放行）",
   "用法：arm\n"
   "      disarm\n"
   "\n"
   "arm    ：强制解锁。跳过「油门最低位 / 摇杆中位 / 倾角 45°」检查，\n"
   "         也不受上次上锁留下的「解锁禁止」标志阻挡，立刻进入已解锁状态。\n"
   "         唯一保留的红线是电机引脚故障（g_motor_fault）。\n"
   "         解锁后油门仍在最低位时电机不会转，推油门才输出。\n"
   "disarm ：强制上锁并清理解锁禁止标志（下次 arm 不会被历史故障挡住）。\n"
   "安全提示：跳过检查意味着可以在倾斜/杆位不正时解锁，台架调试请务必拆桨。\n"
   "若想用严格的检查流程解锁，改走遥控器上的解锁通道（保持 800 ms）。"},

  {"CSC", "", "csc", "操作", "内八/外八手势自检",
   "用法：csc\n"
   "\n"
   "实时打印当前油门/横滚/俯仰/偏航与内八解锁阈值，逐项标记是否达标，\n"
   "并显示保持进度。把两个摇杆掰到内下方（油门最低 + 偏航最右 + 横滚最左\n"
   "+ 俯仰最左）时四项应全部 ✓，再保持 800 ms 即解锁。\n"
   "已解锁时打外八（镜像）保持可上锁。阈值在 config.h 的 kCsc* 里，\n"
   "如果某根杆行程不够（打到底仍 ✗），把对应阈值调小即可。"},

  {"DEBUG", "", "debug", "操作", "调试模式：禁用锁定（开关即持久化）",
   "用法：debug\n"
   "      debug on | off\n"
   "\n"
   "开启后「禁用锁定」：\n"
   "  · 解锁不再检查开关时序/油门最低位/摇杆中位/倾角\n"
   "  · 忽略遥控超时、网页断开、IMU 失效、倾角超限、控制周期超限的自动上锁\n"
   "  · 保留红线：KILL 急停、手动 disarm、电机引脚故障（g_motor_fault）\n"
   "切换后立即写入 NVS，重启仍生效，不需要再执行 save。\n"
   "台架调试请务必拆桨。"},

  {"RESET", "", "reset", "操作", "姿态复位（需上锁）",
   "用法：reset\n"
   "\n"
   "用当前加速度读数重新对准姿态（把当前姿态定义为水平），并清空 PID 积分。\n"
   "需上锁。"},

  {"KILL", "", "kill", "操作", "紧急停止",
   "用法：kill\n"
   "\n"
   "立即上锁、停转电机并报警（复用手动紧急停止通道）。"},

  {"REBOOT", "", "reboot", "操作", "重启飞控",
   "用法：reboot\n"
   "\n"
   "软复位，等同于按复位键。"},

  // ---------------- 调试 ----------------
  {"I2C", "", "i2c", "调试", "I2C 总线扫描",
   "用法：i2c\n"
   "      i2c scan\n"
   "\n"
   "依次扫描 I2C0（IMU 总线）与 I2C1（新传感器总线），列出所有应答地址。\n"
   "新板接线排查首选命令。\n"
   "\n"
   "已知地址：MPU 0x68  QMC5883L 0x0D  VL53L1X 0x29  MS5611 0x76/0x77"},
};

// ============================================================================
// 小工具
// ============================================================================
static void cliUpper(char *s) {
  for (; *s != '\0'; s++) *s = (char)toupper((unsigned char)*s);
}

static const char* cliYesNo(bool v) { return v ? "是" : "否"; }
static const char* cliOkNa(bool v) { return v ? "正常" : "不可用"; }
static const char* cliOnOff(bool v) { return v ? "开" : "关"; }

/**
 * @brief 「需上锁才能执行」的统一拦截（调试模式下放行）
 *
 * 原来 7 处都是裸的 `if (g_armed) { 提示; return; }`。加了调试模式之后，
 * 调参/校准/复位在解锁状态下也应该能用（台架上就是想边看数据边改），
 * 所以集中到一个函数里，只有调试模式才放行。
 * @return true 表示已拦下（调用方应直接 return）
 */
static bool cliBlockedWhileArmed() {
  if (!g_armed) return false;
  if (g_config.debug_mode) return false;      // 调试模式：解锁状态下也允许改参数
  CLI.println(F("请先上锁（disarm）"));
  return true;
}

static const char* cliRcSourceName(uint8_t s) {
  switch (s) {
    case RC_SRC_EXT: return "实体遥控(ELRS)";
    case RC_SRC_WEB: return "网页遥控";
    default: return "无";
  }
}

static const char* cliFailSafeName(uint8_t reason) { return failSafeLabel(reason); }

static const char* cliFilterName(uint8_t mode) {
  switch (mode) {
    case FILTER_MADGWICK: return "Madgwick";
    case FILTER_MAHONY: return "Mahony";
    case FILTER_COMP: return "互补滤波";
    default: return "未知";
  }
}

static const char* cliVoltageLevelName(uint8_t level) {
  switch (level) {
    case 0: return "正常";
    case 1: return "低";
    case 2: return "严重";
    case 3: return "危急";
    default: return "未知";
  }
}

/** 读取一份配置快照（加锁，避免读到一半被网页任务改掉） */
static void cliCopyCfg(RuntimeConfig *c, Tunings *t, FilterMode *fm) {
  portENTER_CRITICAL(&g_cfgMux);
  if (c != nullptr) *c = g_config;
  if (t != nullptr) *t = g_tunings;
  if (fm != nullptr) *fm = g_filter_mode;
  portEXIT_CRITICAL(&g_cfgMux);
}

// ============================================================================
// 帮助系统
// ============================================================================

/** @brief 按名字（或别名）查找帮助条目，找不到返回 nullptr */
static const CliHelpEntry* cliFindHelp(const char *name) {
  const size_t n = sizeof(kCliHelp) / sizeof(kCliHelp[0]);
  for (size_t i = 0; i < n; i++) {
    if (strcmp(name, kCliHelp[i].name) == 0) return &kCliHelp[i];
    if (kCliHelp[i].alias[0] != '\0' && strcmp(name, kCliHelp[i].alias) == 0) return &kCliHelp[i];
  }
  return nullptr;
}

/** @brief 命令总览（按功能分组，一行一条） */
static void cliHelp() {
  CLI.println(F("──────── 命令总览（help <命令> 查看详情）────────"));
  const char *cur_group = nullptr;
  const size_t n = sizeof(kCliHelp) / sizeof(kCliHelp[0]);
  for (size_t i = 0; i < n; i++) {
    const CliHelpEntry &e = kCliHelp[i];
    if (e.group[0] == '\0') continue;            // 不在总览里列出
    if (cur_group == nullptr || strcmp(cur_group, e.group) != 0) {
      cur_group = e.group;
      CLI.printf("【%s】\n", cur_group);
    }
    CLI.printf("  %-26s %s\n", e.display, e.brief);
  }
  CLI.println();
  CLI.println(F("命令名不区分大小写；help all 打印全部详情，motd 查看启动横幅。"));
}

/** @brief 单条命令详情 */
static void cliHelpFor(const char *name) {
  const CliHelpEntry *e = cliFindHelp(name);
  if (e == nullptr) {
    CLI.printf("没有找到命令：%s\n", name);
    CLI.println(F("输入 help 查看命令总览。"));
    return;
  }
  CLI.printf("════════ %s ════════\n", e->display);
  CLI.println(e->detail);
  CLI.println();
}

/** @brief 打印全部命令详情 */
static void cliHelpAll() {
  const size_t n = sizeof(kCliHelp) / sizeof(kCliHelp[0]);
  for (size_t i = 0; i < n; i++) {
    if (kCliHelp[i].group[0] == '\0') continue;  // 隐藏条目（mfr/mrr/mrl）不重复打印
    CLI.printf("════════ %s ════════\n", kCliHelp[i].display);
    CLI.println(kCliHelp[i].detail);
    CLI.println();
  }
}

static void cliVer() {
  CLI.printf("%s\n", FK_ID_NAME);
  CLI.printf("固件版本：%s\n", FK_ID_VERSION);
  CLI.printf("编译时间：%s %s\n", __DATE__, __TIME__);
  CLI.printf("%s\n", FK_ID_SOURCE);
  CLI.printf("%s\n", FK_ID_AUTHOR);
  CLI.printf("%s\n", FK_ID_GITHUB);
}

static void cliStatus() {
  const RcCommand rc = getRcCommand();
  const uint32_t now_ms = millis();
  const uint32_t age = (rc.last_ms == 0) ? 0xFFFFFFFFUL : (now_ms - rc.last_ms);
  const float vb = readVbatt();
  const float dt = g_control_dt;
  const float hz = (dt > 1e-6f) ? (1.0f / dt) : 0.0f;

  CLI.println(F("──────── 飞控状态 ────────"));
  CLI.printf("解锁：%s   解锁禁止：%s   电机故障：%s\n",
                g_armed ? "已解锁" : "已上锁",
                cliYesNo(g_arm_inhibit), cliYesNo(g_motor_fault));
  if (g_config.debug_mode) {
    CLI.println(F("调试模式：开启（禁用锁定：跳过解锁检查、忽略自动安全上锁；debug off 可关闭）"));
  }
  // 解锁通道的现场值：MC8C 之类的遥控器如果 CH5 没分配/开关一直拨在上位，飞控不会自动解锁
  uint16_t ch_raw[16];
  const uint8_t ch_n = rcExtGetChannels(ch_raw, 16);
  const unsigned arm_us = (ch_n > kExtRcArmChannel) ? (unsigned)ch_raw[kExtRcArmChannel] : 0u;
  CLI.printf("解锁开关：%s   实体遥控 CH%u=%u us（> %d us 视为解锁请求）\n",
                armSwitchLowSeen() ? "上电后已在低位出现过 ✓" : "上电后还没回到过低位 ✗（本次开机不会自动解锁）",
                (unsigned)(kExtRcArmChannel + 1), arm_us,
                (int)(1000.0f + kExtRcArmThreshold * 1000.0f));
  CLI.printf("姿态：横滚 %.1f°  俯仰 %.1f°  偏航 %.1f°\n", g_roll_deg, g_pitch_deg, g_yaw_deg);
  CLI.printf("角速度：%.2f  %.2f  %.2f °/s\n",
                g_last_imu.gx_dps, g_last_imu.gy_dps, g_last_imu.gz_dps);
  // IMU 数据新鲜度：掉压/接触不良时最常见的表现是"读数卡住不变"或"寄存器突然全 0x00"
  {
    const uint32_t imu_age = (g_imu_last_ok_ms == 0) ? 0xFFFFFFFFUL : (now_ms - g_imu_last_ok_ms);
    if (imu_age == 0xFFFFFFFFUL) {
      CLI.println(F("IMU 数据：从未读到过（开机就失败，看开机日志的 [imu] 行）"));
    } else if (imu_age > 1000) {
      CLI.printf("IMU 数据：⚠ 已 %lu ms 没有新样本（读数卡住 / IMU 掉压或接触不良）\n",
                    (unsigned long)imu_age);
    } else {
      CLI.printf("IMU 数据：%lu ms 前更新 ✓\n", (unsigned long)imu_age);
    }
    if (!isnan(vb) && vb < kLowBattWarnV) {
      CLI.printf("供电提示：电池 %.2f V < %.2f V，WiFi/电机大电流时 3V3 可能欠压——\n",
                    vb, (double)kLowBattWarnV);
      CLI.println(F("          这正是「IMU 跑一会儿就掉线、甚至莫名崩溃」的典型诱因"));
    }
  }
  CLI.printf("堆内存：空闲 %u KB  最低 %u KB  最大连续块 %u KB\n",
                (unsigned)(ESP.getFreeHeap() / 1024),
                (unsigned)(ESP.getMinFreeHeap() / 1024),
                (unsigned)(ESP.getMaxAllocHeap() / 1024));
  CLI.printf("遥控：来源=%s  油门=%.2f  横滚=%.2f  俯仰=%.2f  偏航=%.2f  指令年龄=%lu ms\n",
                cliRcSourceName((uint8_t)g_rc_source), rc.throttle, rc.roll, rc.pitch, rc.yaw,
                (unsigned long)age);
  CLI.printf("控制：dt=%.2f ms（%.0f Hz）  周期区间 %.2f ~ %.2f ms\n",
                dt * 1000.0f, hz, g_dt_min * 1000.0f, g_dt_max * 1000.0f);
  CLI.printf("电池：%.2f V\n", vb);
  CLI.printf("定高：%s   高度源：%s   气压高度=%.2f m   激光=%.2f m\n",
                cliOnOff(altHoldEngaged()), cliOkNa(altHoldSensorOk()),
                g_sensors.baro_alt_m, g_sensors.tof_m);
  CLI.printf("故障：%s\n", cliFailSafeName(g_last_fs));
  CLI.printf("电机：%.2f %.2f %.2f %.2f\n",
                g_motor_last[0], g_motor_last[1], g_motor_last[2], g_motor_last[3]);
  // 直接读回 LEDC 寄存器里的占空比：这是判断「固件在下令转」还是「硬件自己在转」的关键
  if (motorsOutputReady()) {
    CLI.printf("电机占空比：%u %u %u %u / %d（0 = 完全停转）\n",
                  (unsigned)ledcRead(kMotor0Pin), (unsigned)ledcRead(kMotor1Pin),
                  (unsigned)ledcRead(kMotor2Pin), (unsigned)ledcRead(kMotor3Pin),
                  (int)kPwmMaxDuty);
  } else {
    CLI.println(F("电机占空比：LEDC 未绑定（四路引脚已拉低，硬件上不应转动）"));
  }
  CLI.printf("消息：%s\n", g_status_msg[0] ? g_status_msg : "-");
}

static void cliAtt() {
  CLI.println(F("──────── 姿态 ────────"));
  CLI.printf("欧拉角：横滚 %.2f°  俯仰 %.2f°  偏航 %.2f°\n", g_roll_deg, g_pitch_deg, g_yaw_deg);
  CLI.printf("角速度：%.2f  %.2f  %.2f °/s\n",
                g_last_imu.gx_dps, g_last_imu.gy_dps, g_last_imu.gz_dps);
  FilterMode fm = kFilterMode;
  cliCopyCfg(nullptr, nullptr, &fm);
  CLI.printf("姿态滤波器：%s\n", cliFilterName((uint8_t)fm));
}

static void cliImu() {
  const float ax = g_last_imu.ax_g, ay = g_last_imu.ay_g, az = g_last_imu.az_g;
  const float norm = sqrtf(ax * ax + ay * ay + az * az);
  FilterMode fm = kFilterMode;
  cliCopyCfg(nullptr, nullptr, &fm);

  CLI.println(F("──────── IMU ────────"));
  CLI.printf("加速度：%.3f  %.3f  %.3f g（模长 %.3f）\n", ax, ay, az, norm);
  CLI.printf("角速度：%.2f  %.2f  %.2f °/s\n",
                g_last_imu.gx_dps, g_last_imu.gy_dps, g_last_imu.gz_dps);
  CLI.printf("姿态：横滚 %.2f°  俯仰 %.2f°  偏航 %.2f°\n", g_roll_deg, g_pitch_deg, g_yaw_deg);
  CLI.printf("滤波器：%s\n", cliFilterName((uint8_t)fm));
  CLI.printf("静止判断：%s（用于自动水平校准）\n",
                isImuStationary(g_last_imu) ? "静止" : "运动");
  if (norm < 0.3f) {
    CLI.println(F("⚠ 加速度模长接近 0：滤波器没有重力参考，姿态会持续漂移，且永远不会判为静止。"));
    CLI.println(F("   请执行 imu raw 看寄存器：PWR_MGMT_2 的 bit3~5 非 0 = 加速度轴被禁用。"));
  }
}

static void cliSensors() {
  CLI.println(F("──────── 传感器 ────────"));
  CLI.printf("MS5611    %s  高度 %.2f m  温度 %.2f ℃  压力 %.0f Pa\n",
                cliOkNa(g_sensors.baro_ok), g_sensors.baro_alt_m, g_sensors.baro_temp_c,
                g_sensors.baro_pressure_pa);
  CLI.printf("VL53L1X   %s  距离 %.2f m\n", cliOkNa(g_sensors.tof_ok), g_sensors.tof_m);
  CLI.printf("QMC5883L  %s  航向 %.1f°  原始 (%d, %d, %d)\n",
                cliOkNa(g_sensors.mag_ok), g_sensors.mag_heading_deg,
                (int)g_sensors.mag_x, (int)g_sensors.mag_y, (int)g_sensors.mag_z);
  CLI.printf("PMW3901   %s  速度 vx=%.2f vy=%.2f m/s  质量 %.0f  计数 (%d, %d)\n",
                cliOkNa(g_sensors.flow_ok), g_sensors.flow_vx_ms, g_sensors.flow_vy_ms,
                g_sensors.flow_quality, (int)g_sensors.flow_dx, (int)g_sensors.flow_dy);
  CLI.printf("ELRS      %s  链路 %s\n", cliOkNa(g_sensors.ext_rc_ok),
                rcExtActive() ? "在线" : "丢失");
  CLI.printf("高度源：%s\n",
                (g_sensors.tof_ok && g_sensors.tof_m > 0.03f)
                    ? "激光测距（低空优先）"
                    : (g_sensors.baro_ok ? "气压计" : "无"));
}

static void cliBaro() {
  CLI.println(F("──────── 气压计 ────────"));
  CLI.printf("状态：%s\n", cliOkNa(g_sensors.baro_ok));
  CLI.printf("压力：%.0f Pa\n", g_sensors.baro_pressure_pa);
  CLI.printf("温度：%.2f ℃\n", g_sensors.baro_temp_c);
  CLI.printf("相对高度：%.2f m\n", g_sensors.baro_alt_m);
  CLI.println(F("提示：baro reset 把当前位置重新标定为 0 米"));
}

static void cliMag() {
  CLI.println(F("──────── 磁罗盘 ────────"));
  CLI.printf("状态：%s\n", cliOkNa(g_sensors.mag_ok));
  CLI.printf("原始值：X=%d  Y=%d  Z=%d\n",
                (int)g_sensors.mag_x, (int)g_sensors.mag_y, (int)g_sensors.mag_z);
  CLI.printf("航向（倾斜补偿后）：%.1f°\n", g_sensors.mag_heading_deg);
  CLI.println(F("提示：硬磁偏置 kMagOffX/Y/Z 在 sensors.ino 中，可按实测填值"));
}

static void cliTof() {
  CLI.println(F("──────── 激光测距 ────────"));
  CLI.printf("状态：%s\n", cliOkNa(g_sensors.tof_ok));
  CLI.printf("距离：%.3f m\n", g_sensors.tof_m);
  CLI.printf("定高使用：%s\n",
                (g_sensors.tof_ok && g_sensors.tof_m > 0.03f && g_sensors.tof_m < kAhTofMaxM)
                    ? "是（低于 2 m 时优先）"
                    : "否");
}

static void cliFlow() {
  CLI.println(F("──────── 光流 ────────"));
  CLI.printf("状态：%s\n", cliOkNa(g_sensors.flow_ok));
  CLI.printf("原始位移：dx=%d  dy=%d\n", (int)g_sensors.flow_dx, (int)g_sensors.flow_dy);
  CLI.printf("质量：%.0f\n", g_sensors.flow_quality);
  CLI.printf("估计速度：vx=%.2f  vy=%.2f m/s（机体系）\n",
                g_sensors.flow_vx_ms, g_sensors.flow_vy_ms);
  CLI.println(F("提示：比例系数 kFlowRadPerCount 与安装方向需按实物标定"));
}

static void cliRc() {
  const RcCommand rc = getRcCommand();
  const uint32_t now_ms = millis();
  const uint32_t age = (rc.last_ms == 0) ? 0xFFFFFFFFUL : (now_ms - rc.last_ms);
  uint8_t prio = kRcPriorityExtFirst;
  portENTER_CRITICAL(&g_cfgMux);
  prio = g_config.rc_priority;
  portEXIT_CRITICAL(&g_cfgMux);

  CLI.println(F("──────── 遥控 ────────"));
  CLI.printf("来源：%s   指令年龄：%lu ms\n",
                cliRcSourceName((uint8_t)g_rc_source), (unsigned long)age);
  CLI.printf("杆量：油门 %.2f  横滚 %.2f  俯仰 %.2f  偏航 %.2f\n",
                rc.throttle, rc.roll, rc.pitch, rc.yaw);
  CLI.printf("解锁请求：%s\n", cliYesNo(rc.arm_request));
  CLI.printf("控制优先级：%s\n",
                prio == kRcPriorityWebFirst ? "网页优先" : "实体遥控优先");
  CLI.printf("实体遥控：%s   协议：%s   有效帧：%lu\n",
                rcExtActive() ? "在线" : "离线",
                rcExtProtocolName(), (unsigned long)rcExtFrameCount());
  if (!rcExtActive()) {
    CLI.println(F("提示：协议名一直显示 none = 没收到任何合法帧"));
    CLI.println(F("      检查 GPIO4 接线（信号线接 RX、GND 共地）、接收机是否对频"));
    CLI.println(F("      SBUS 需电平反相、ELRS 需 8N1；固件已自动轮流试 CRSF/SBUS(反相)/SBUS(非反相)"));
    CLI.println(F("      逐项排查请打：rc probe（看线上到底有没有数据、哪种参数能解出字节）"));
  }
}

static void cliRcRaw() {
  uint16_t ch[16] = {0};
  CLI.printf("──────── 遥控原始通道（μs，协议：%s）────────\n", rcExtProtocolName());
  if (!rcExtGetChannels(ch, 16)) {
    CLI.println(F("尚未收到实体遥控数据（检查 GPIO4 接线、接收机对频、协议是否匹配）"));
    return;
  }
  for (uint8_t i = 0; i < 16; i++) {
    CLI.printf("CH%-2u=%4u%s", (unsigned)(i + 1), (unsigned)ch[i], ((i % 4) == 3) ? "\n" : "  ");
  }
}

static void cliPower() {
  CLI.println(F("──────── 电源 ────────"));
  CLI.printf("电池电压：%.2f V\n", readVbatt());
  CLI.printf("告警等级：%s\n", cliVoltageLevelName(voltageAlertLevel()));
}

static void cliLed() {
  CLI.println(F("──────── LED ────────"));
  CLI.printf("LED 模式：%u\n", (unsigned)g_led_mode);
  CLI.printf("电压告警等级：%s\n", cliVoltageLevelName(voltageAlertLevel()));
}

static void cliTime() {
  const uint32_t ms = millis();
  const float dt = g_control_dt;
  const float avg = (g_loop_count > 0) ? (g_dt_sum / (float)g_loop_count) : 0.0f;

  CLI.println(F("──────── 时间与周期 ────────"));
  CLI.printf("运行时间：%.1f 秒（%lu ms）\n", ms / 1000.0f, (unsigned long)ms);
  CLI.printf("控制周期：%.2f ms（%.0f Hz）\n", dt * 1000.0f, (dt > 1e-6f) ? (1.0f / dt) : 0.0f);
  CLI.printf("周期统计：最小 %.2f  最大 %.2f  平均 %.2f ms\n",
                g_dt_min * 1000.0f, g_dt_max * 1000.0f, avg * 1000.0f);
  CLI.printf("控制循环计数：%lu\n", (unsigned long)g_loop_count);
  CLI.printf("主频：%u MHz\n", (unsigned)ESP.getCpuFreqMHz());
}

static void cliSys() {
  CLI.println(F("──────── 系统信息 ────────"));
  CLI.printf("芯片：%s  修订 %u  主频 %u MHz\n",
                ESP.getChipModel(), (unsigned)ESP.getChipRevision(),
                (unsigned)ESP.getCpuFreqMHz());
  CLI.printf("温度：%.1f ℃\n", temperatureRead());
  CLI.printf("堆内存：总 %u KB  空闲 %u KB  最低 %u KB\n",
                (unsigned)(ESP.getHeapSize() / 1024), (unsigned)(ESP.getFreeHeap() / 1024),
                (unsigned)(ESP.getMinFreeHeap() / 1024));
  if (ESP.getPsramSize() > 0) {
    CLI.printf("PSRAM：总 %u KB  空闲 %u KB\n",
                  (unsigned)(ESP.getPsramSize() / 1024), (unsigned)(ESP.getFreePsram() / 1024));
  } else {
    CLI.println(F("PSRAM：无"));
  }
  CLI.printf("运行时间：%.1f 秒\n", millis() / 1000.0f);
  CLI.printf("复位原因：%s\n", resetReasonName((uint8_t)esp_reset_reason()));
  CLI.printf("固件：%s（%s %s）\n", FK_ID_VERSION, __DATE__, __TIME__);

  // FreeRTOS 任务表
  const UBaseType_t taskCount = uxTaskGetNumberOfTasks();
  if (taskCount == 0) return;
  TaskStatus_t *st = new TaskStatus_t[taskCount];
  if (st == nullptr) { CLI.println(F("任务表：内存不足，跳过")); return; }
  uint32_t total = 0;
  const UBaseType_t n = uxTaskGetSystemState(st, taskCount, &total);
  if (n == 0) { delete[] st; CLI.println(F("任务表：未启用统计（configUSE_TRACE_FACILITY）")); return; }

  CLI.println(F("编号  任务名             最小栈  优先级 核心 CPU%"));
  for (UBaseType_t i = 0; i < n; i++) {
    char core[4];
    if (st[i].xCoreID == tskNO_AFFINITY) snprintf(core, sizeof(core), "*");
    else snprintf(core, sizeof(core), "%u", (unsigned)st[i].xCoreID);
    const int cpu = (total > 0) ? (int)(st[i].ulRunTimeCounter / (total / 100)) : 0;
    CLI.printf("%-5u%-20s%-8u%-7u%-5s%d\n",
                  (unsigned)st[i].xTaskNumber, st[i].pcTaskName,
                  (unsigned)st[i].usStackHighWaterMark, (unsigned)st[i].uxCurrentPriority,
                  core, cpu);
  }
  delete[] st;
}

static void cliWeb() {
  CLI.println(F("──────── 网页 / WiFi ────────"));
  CLI.printf("WiFi 模式：AP\n");
  CLI.printf("热点名称：%s\n", WiFi.softAPSSID().c_str());
  CLI.printf("IP 地址：%s\n", WiFi.softAPIP().toString().c_str());
  CLI.printf("接入设备：%u\n", (unsigned)WiFi.softAPgetStationNum());
  CLI.printf("WebSocket 客户端：%u\n", (unsigned)g_ws.count());
  const uint32_t cid = wsControllerId();
  if (cid != 0) CLI.printf("当前控制者：客户端 #%lu\n", (unsigned long)cid);
  else CLI.println(F("当前控制者：无（第一个连接的网页自动接管）"));
  CLI.println(F("提示：浏览器打开 http://192.168.4.1/"));
}

static void cliWifi() {
  CLI.println(F("──────── WiFi ────────"));
  CLI.printf("热点名称：%s\n", kApSsid);
  CLI.printf("热点密码：%s\n", kApPass);
  CLI.printf("IP 地址：%s\n", WiFi.softAPIP().toString().c_str());
  CLI.printf("MAC 地址：%s\n", WiFi.softAPmacAddress().c_str());
  CLI.printf("信道：%u\n", (unsigned)WiFi.channel());
  CLI.printf("接入设备：%u\n", (unsigned)WiFi.softAPgetStationNum());
}

static void cliTelem() {
  CLI.println(F("──────── 最近遥测 JSON ────────"));
  if (g_last_telemetry_json[0] == '\0') {
    CLI.println(F("尚未发送遥测（网页未连接或遥测周期未到）"));
    return;
  }
  CLI.printf("长度：%u 字节\n", (unsigned)strlen(g_last_telemetry_json));
  CLI.println(g_last_telemetry_json);
}

static void cliLog() {
  const uint8_t n = logEventCount();
  if (n == 0) { CLI.println(F("事件日志为空")); return; }
  CLI.printf("──────── 事件日志（%u 条，最旧在上）────────\n", (unsigned)n);
  for (uint8_t i = 0; i < n; i++) {
    uint32_t ms = 0;
    char msg[64];
    if (logEventGet(i, &ms, msg, sizeof(msg))) {
      CLI.printf("[%8lu ms] %s\n", (unsigned long)ms, msg);
    }
  }
}

// ============================================================================
// 参数类命令
// ============================================================================
static void cliCfg() {
  RuntimeConfig c;
  FilterMode fm = kFilterMode;
  cliCopyCfg(&c, nullptr, &fm);

  CLI.println(F("──────── 运行时参数 ────────"));
  CLI.printf("MAX_ANGLE=%g    MAX_YAW_RATE=%g    TILT_DISARM=%g\n",
                c.max_angle_deg, c.max_yaw_rate_dps, c.tilt_disarm_deg);
  CLI.printf("CMD_TIMEOUT=%lu    TELEM_MS=%lu\n",
                (unsigned long)c.cmd_timeout_ms, (unsigned long)c.telem_period_ms);
  CLI.printf("TORQUE_MIN=%g    TORQUE_SLOPE=%g\n",
                c.torque_scale_min, c.torque_scale_slope);
  CLI.printf("RC_PRIORITY=%u（%s）    IMU_FILTER=%u（%s）\n",
                (unsigned)c.rc_priority,
                c.rc_priority == kRcPriorityWebFirst ? "网页优先" : "实体优先",
                (unsigned)fm, cliFilterName((uint8_t)fm));
  CLI.printf("AH_KP=%g    AH_KI=%g    AH_KD=%g    AH_MAX_CORR=%g\n",
                g_ah_kp, g_ah_ki, g_ah_kd, g_ah_max_corr);
  CLI.printf("DEBUG=%u（%s）\n", (unsigned)c.debug_mode,
                c.debug_mode ? "禁用锁定（调试模式）" : "正常锁定");
  CLI.println(F("提示：set <KEY> <VALUE> 修改，save 保存到 NVS（debug 例外，切换即保存）"));
}

/** 打印单个参数（p <KEY>） */
static void cliPrintParam(const char *key) {
  RuntimeConfig c;
  FilterMode fm = kFilterMode;
  cliCopyCfg(&c, nullptr, &fm);

  if (strcmp(key, "MAX_ANGLE") == 0) CLI.printf("MAX_ANGLE = %g\n", c.max_angle_deg);
  else if (strcmp(key, "MAX_YAW_RATE") == 0) CLI.printf("MAX_YAW_RATE = %g\n", c.max_yaw_rate_dps);
  else if (strcmp(key, "TILT_DISARM") == 0) CLI.printf("TILT_DISARM = %g\n", c.tilt_disarm_deg);
  else if (strcmp(key, "CMD_TIMEOUT") == 0) CLI.printf("CMD_TIMEOUT = %lu\n", (unsigned long)c.cmd_timeout_ms);
  else if (strcmp(key, "TELEM_MS") == 0) CLI.printf("TELEM_MS = %lu\n", (unsigned long)c.telem_period_ms);
  else if (strcmp(key, "TORQUE_MIN") == 0) CLI.printf("TORQUE_MIN = %g\n", c.torque_scale_min);
  else if (strcmp(key, "TORQUE_SLOPE") == 0) CLI.printf("TORQUE_SLOPE = %g\n", c.torque_scale_slope);
  else if (strcmp(key, "RC_PRIORITY") == 0) CLI.printf("RC_PRIORITY = %u\n", (unsigned)c.rc_priority);
  else if (strcmp(key, "DEBUG") == 0) CLI.printf("DEBUG = %u（%s）\n", (unsigned)c.debug_mode, c.debug_mode ? "禁用锁定" : "正常锁定");
  else if (strcmp(key, "IMU_FILTER") == 0) CLI.printf("IMU_FILTER = %u（%s）\n", (unsigned)fm, cliFilterName((uint8_t)fm));
  else if (strcmp(key, "AH_KP") == 0) CLI.printf("AH_KP = %g\n", g_ah_kp);
  else if (strcmp(key, "AH_KI") == 0) CLI.printf("AH_KI = %g\n", g_ah_ki);
  else if (strcmp(key, "AH_KD") == 0) CLI.printf("AH_KD = %g\n", g_ah_kd);
  else if (strcmp(key, "AH_MAX_CORR") == 0) CLI.printf("AH_MAX_CORR = %g\n", g_ah_max_corr);
  else CLI.printf("未知参数：%s（输入 cfg 查看全部）\n", key);
}

static void cliPid() {
  Tunings t;
  cliCopyCfg(nullptr, &t, nullptr);

  CLI.println(F("──────── PID 参数 ────────"));
  CLI.printf("ANGLE  Kp=%.6f  Ki=%.6f  Kd=%.6f\n", t.angle.kp, t.angle.ki, t.angle.kd);
  CLI.printf("RATE   Kp=%.6f  Ki=%.6f  Kd=%.6f\n", t.rate.kp, t.rate.ki, t.rate.kd);
  CLI.printf("YAW    Kp=%.6f  Ki=%.6f  Kd=%.6f\n", t.yaw.kp, t.yaw.ki, t.yaw.kd);
}

static void cliMotors() {
  CLI.printf("电机输出：%.3f %.3f %.3f %.3f\n",
                g_motor_last[0], g_motor_last[1], g_motor_last[2], g_motor_last[3]);
  MotorTestState mt;
  if (getMotorTestState(&mt)) {
    CLI.printf("电机测试：编号 %u  油门 %.2f\n", (unsigned)mt.index, mt.throttle);
  } else {
    CLI.println(F("电机测试：空闲"));
  }
}

/** 电机编号别名（mt 的简写），与 UI 的 M0~M3 编号一致 */
static void cliMotorAlias(const char *name, uint8_t idx, char *thr_s, char *ms_s) {
  if (cliBlockedWhileArmed()) return;
  const float thr = (thr_s != nullptr) ? atof(thr_s) : 0.15f;
  const uint32_t ms = (ms_s != nullptr) ? (uint32_t)atol(ms_s) : 1500;
  if (startMotorTest(idx, thr, ms)) {
    CLI.printf("电机 %s（编号 %u）：油门 %.2f，持续 %lu ms\n",
                  name, (unsigned)idx, thr, (unsigned long)ms);
  } else {
    CLI.println(F("测试失败：参数无效（油门 0~0.2，时长 50~2000 ms）"));
  }
}

// ============================================================================
// 调试类命令
// ============================================================================
static void cliI2cScanBus(const char *name, TwoWire *bus, int sda, int scl) {
  CLI.printf("%s  SDA=%d  SCL=%d\n", name, sda, scl);
  bus->begin(sda, scl, kSensorI2cHz);
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    bus->beginTransmission(addr);
    if (bus->endTransmission() == 0) {
      CLI.printf("  发现设备：0x%02X\n", (unsigned)addr);
      found++;
    }
  }
  if (found == 0) CLI.println(F("  未发现设备"));
}

static void cliI2c() {
  CLI.println(F("──────── I2C 扫描 ────────"));
  cliI2cScanBus("I2C0（Wire / IMU 总线）", &Wire, kI2cSda, kI2cScl);
#if kTofI2cBus
  // 激光单独挂一条总线（火龙果 2.0：SCL17 / SDA16）
  cliI2cScanBus("I2C1（Wire1 / 激光测距）", &Wire1, kTofI2cSda, kTofI2cScl);
#elif kSensorI2cBus
  cliI2cScanBus("I2C1（Wire1 / 新传感器总线）", &Wire1, kSensorI2cSda, kSensorI2cScl);
#endif
  CLI.printf("已知地址：MPU 0x68  QMC5883L 0x0D  VL53L1X 0x29  MS5611 0x76/0x77\n");
}

/** 对外入口（启动自检 / 其他模块调用），实现即 cliI2c() */
void i2cScanPrint() { cliI2c(); }

static void cliDump() {
  cliStatus();
  cliSensors();
  cliRc();
  cliCfg();
  cliPid();
  cliTime();
}

// ============================================================================
// 命令分发
// ============================================================================
static void cliExecute(char *line) {
  char *saveptr = nullptr;
  char *cmd = strtok_r(line, " \t", &saveptr);
  if (cmd == nullptr) return;
  cliUpper(cmd);

  // ---------------- 帮助 / 信息 ----------------
  if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
    // help            命令总览
    // help <命令>     单条命令详情
    // help all        全部详情
    char *arg = strtok_r(nullptr, " \t", &saveptr);
    if (arg == nullptr) { cliHelp(); return; }
    cliUpper(arg);
    if (strcmp(arg, "ALL") == 0) { cliHelpAll(); return; }
    cliHelpFor(arg);
    return;
  }
  if (strcmp(cmd, "MOTD") == 0) { CLI.print(kMotd); CLI.println(); return; }
  if (strcmp(cmd, "VER") == 0) { cliVer(); return; }
  if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "ST") == 0) { cliStatus(); return; }
  if (strcmp(cmd, "ATT") == 0) { cliAtt(); return; }
  if (strcmp(cmd, "IMU") == 0) {
    char *sub = strtok_r(nullptr, " \t", &saveptr);
    if (sub != nullptr) {
      cliUpper(sub);
      if (strcmp(sub, "RAW") == 0 || strcmp(sub, "REG") == 0) {
        g_imu.dumpRegs();
        return;
      }
      if (strcmp(sub, "RESET") == 0 || strcmp(sub, "REINIT") == 0) {
        imuReinit();
        return;
      }
      CLI.println(F("用法：imu [raw|reset]"));
      return;
    }
    cliImu();
    return;
  }
  if (strcmp(cmd, "SENSORS") == 0 || strcmp(cmd, "SEN") == 0) { cliSensors(); return; }
  if (strcmp(cmd, "PW") == 0) { cliPower(); return; }
  if (strcmp(cmd, "LED") == 0) { cliLed(); return; }
  if (strcmp(cmd, "TIME") == 0) { cliTime(); return; }
  if (strcmp(cmd, "SYS") == 0) { cliSys(); return; }
  if (strcmp(cmd, "WEB") == 0) { cliWeb(); return; }
  if (strcmp(cmd, "WIFI") == 0) { cliWifi(); return; }
  if (strcmp(cmd, "ESPNOW") == 0) { espnow_link::printInfo(); return; }
  if (strcmp(cmd, "KEY") == 0) {
    // 电脑端向导「同步密钥」用的入口：口令 ≤32 字节，或 32 位十六进制
    char *arg = strtok_r(nullptr, " \t", &saveptr);
    if (arg == nullptr) { CLI.println(F("用法：key <口令>  或  key <32 位十六进制>")); return; }
    if (!espnow_link::setPairKey(arg, strlen(arg))) {
      CLI.println(F("密钥被拒：口令需 8..32 字节，或给 32 位十六进制"));
      return;
    }
    CLI.printf("密钥已更新（%u 字节）并写入 NVS；电脑端也要改成同一个\n",
               (unsigned)strlen(arg));
    return;
  }
  if (strcmp(cmd, "TELEM") == 0) { cliTelem(); return; }
  if (strcmp(cmd, "DUMP") == 0) { cliDump(); return; }
  if (strcmp(cmd, "MOT") == 0) { cliMotors(); return; }

  // ---------------- 传感器 ----------------
  if (strcmp(cmd, "BARO") == 0) {
    char *sub = strtok_r(nullptr, " \t", &saveptr);
    if (sub != nullptr) {
      cliUpper(sub);
      if (strcmp(sub, "RESET") == 0) {
        g_baro_cal_request = true;
        CLI.println(F("气压零位校准已排队：把当前位置标定为 0 米"));
      } else {
        CLI.println(F("用法：baro [reset]"));
      }
      return;
    }
    cliBaro();
    return;
  }
  if (strcmp(cmd, "MAG") == 0) { cliMag(); return; }
  if (strcmp(cmd, "TOF") == 0) {
    char *sub = strtok_r(nullptr, " \t", &saveptr);
    if (sub != nullptr) {
      cliUpper(sub);
      if (strcmp(sub, "PROBE") == 0) {
        tofProbe();
        return;
      }
      CLI.println(F("用法：tof [probe]"));
      return;
    }
    cliTof();
    return;
  }
  if (strcmp(cmd, "FLOW") == 0) {
    char *sub = strtok_r(nullptr, " \t", &saveptr);
    if (sub != nullptr) {
      cliUpper(sub);
      if (strcmp(sub, "PROBE") == 0) {
        flowProbe();
        return;
      }
      CLI.println(F("用法：flow [probe]"));
      return;
    }
    cliFlow();
    return;
  }

  // ---------------- 遥控 ----------------
  if (strcmp(cmd, "RC") == 0) {
    char *sub = strtok_r(nullptr, " \t", &saveptr);
    if (sub != nullptr) {
      cliUpper(sub);
      if (strcmp(sub, "PROBE") == 0) {
        // 允许 `rc probe <引脚>`：怀疑丝印与厂家引脚表不符时，直接扫别的脚
        char *pin_arg = strtok_r(nullptr, " \t", &saveptr);
        const int pin = (pin_arg != nullptr) ? atoi(pin_arg) : -1;
        rcExtProbe(pin);
        return;
      }
      CLI.println(F("用法：rc [raw|probe] [引脚]"));
      return;
    }
    cliRc();
    return;
  }

  // ---------------- 事件日志 ----------------
  if (strcmp(cmd, "LOG") == 0) {
    char *sub = strtok_r(nullptr, " \t", &saveptr);
    if (sub != nullptr) {
      cliUpper(sub);
      if (strcmp(sub, "CLEAR") == 0) {
        logEventClear();
        CLI.println(F("事件日志已清空"));
        return;
      }
      CLI.println(F("用法：log [clear]"));
      return;
    }
    cliLog();
    return;
  }

  // ---------------- 参数读写（p 与 set 等价） ----------------
  if (strcmp(cmd, "P") == 0 || strcmp(cmd, "SET") == 0) {
    char *key = strtok_r(nullptr, " \t", &saveptr);
    if (key == nullptr) {
      if (strcmp(cmd, "P") == 0) { cliCfg(); return; }
      CLI.println(F("用法：set <KEY> <VALUE>  或  p <KEY> [VALUE]"));
      return;
    }
    cliUpper(key);
    char *val = strtok_r(nullptr, " \t", &saveptr);
    if (val == nullptr) { cliPrintParam(key); return; }
    if (applyConfigValue(key, val)) {
      if (strcmp(key, "DEBUG") == 0) {
        // 调试模式按需求「默认持久化」：走 set/p 修改也立刻落盘，不用再敲 save
        saveTunings();
        CLI.printf("已设置 %s = %s（调试模式切换即保存，已写入 NVS）\n", key, val);
        if (g_config.debug_mode) {
          CLI.println(F("  ⚠ 已禁用锁定：跳过解锁检查、忽略自动安全上锁；台架调试请拆桨"));
        }
      } else {
        CLI.printf("已设置 %s = %s（用 save 持久化）\n", key, val);
      }
      cliPrintParam(key);
    } else {
      CLI.printf("未知参数：%s（输入 cfg 查看全部）\n", key);
    }
    return;
  }

  // ---------------- PID ----------------
  if (strcmp(cmd, "PID") == 0) {
    char *tag = strtok_r(nullptr, " \t", &saveptr);
    if (tag == nullptr) { cliPid(); return; }
    char *kp_s = strtok_r(nullptr, " \t", &saveptr);
    char *ki_s = strtok_r(nullptr, " \t", &saveptr);
    char *kd_s = strtok_r(nullptr, " \t", &saveptr);
    if (kp_s == nullptr || ki_s == nullptr || kd_s == nullptr) {
      CLI.println(F("用法：pid <ANGLE|RATE|YAW> <kp> <ki> <kd>"));
      return;
    }
    cliUpper(tag);
    if (applyPidTuning(tag, atof(kp_s), atof(ki_s), atof(kd_s))) {
      CLI.printf("已设置 %s  Kp=%.6f Ki=%.6f Kd=%.6f（用 save 持久化）\n",
                    tag, atof(kp_s), atof(ki_s), atof(kd_s));
    } else {
      CLI.println(F("设置失败：标签必须是 ANGLE/RATE/YAW，且数值有效"));
    }
    return;
  }

  // ---------------- 保存 / 恢复默认 / 姿态复位 ----------------
  if (strcmp(cmd, "SAVE") == 0) {
    if (cliBlockedWhileArmed()) return;
    saveTunings();
    CLI.println(F("参数已保存到 NVS"));
    return;
  }
  if (strcmp(cmd, "PRESET") == 0) {
    if (cliBlockedWhileArmed()) return;
    resetParametersToDefaults();
    CLI.println(F("参数已恢复默认值并保存"));
    return;
  }
  if (strcmp(cmd, "RESET") == 0) {
    if (cliBlockedWhileArmed()) return;
    resetAttitudeEstimate();
    CLI.println(F("姿态与 PID 已复位（当前姿态定义为水平）"));
    return;
  }

  // ---------------- 校准 ----------------
  if (strcmp(cmd, "CAL") == 0) {
    char *what = strtok_r(nullptr, " \t", &saveptr);
    if (what == nullptr) { CLI.println(F("用法：cal level|gyro|baro")); return; }
    cliUpper(what);
    if (cliBlockedWhileArmed()) return;
    if (strcmp(what, "LEVEL") == 0) {
      requestCalibration(CAL_REQ_LEVEL);
      CLI.println(F("水平校准已排队（保持静止水平）"));
    } else if (strcmp(what, "GYRO") == 0) {
      requestCalibration(CAL_REQ_GYRO);
      CLI.println(F("陀螺仪校准已排队（约 1 秒，保持静止）"));
    } else if (strcmp(what, "BARO") == 0) {
      g_baro_cal_request = true;
      CLI.println(F("气压零位校准已排队"));
    } else {
      CLI.println(F("用法：cal level|gyro|baro"));
    }
    return;
  }

  // ---------------- 定高 ----------------
  if (strcmp(cmd, "AH") == 0) {
    char *v = strtok_r(nullptr, " \t", &saveptr);
    if (v == nullptr) {
      CLI.printf("定高：%s   高度源：%s   输出油门：%.2f\n",
                    cliOnOff(altHoldEngaged()), cliOkNa(altHoldSensorOk()), altHoldThrottle());
      return;
    }
    cliUpper(v);
    const bool on = (strcmp(v, "ON") == 0 || strcmp(v, "1") == 0);
    const bool off = (strcmp(v, "OFF") == 0 || strcmp(v, "0") == 0);
    if (!on && !off) { CLI.println(F("用法：ah on|off")); return; }
    if (altHoldRequest(on)) {
      CLI.printf("定高%s\n", on ? "请求已受理（下个控制周期生效）" : "已关闭");
    } else {
      CLI.println(F("定高开启失败：需已解锁且高度源可用"));
    }
    return;
  }

  // ---------------- 遥控优先级 ----------------
  if (strcmp(cmd, "RCP") == 0) {
    char *v = strtok_r(nullptr, " \t", &saveptr);
    if (v == nullptr) {
      RuntimeConfig c;
      cliCopyCfg(&c, nullptr, nullptr);
      CLI.printf("控制优先级：%u（%s）\n", (unsigned)c.rc_priority,
                    c.rc_priority == kRcPriorityWebFirst ? "网页优先" : "实体遥控优先");
      return;
    }
    const int n = atoi(v);
    if (n != kRcPriorityExtFirst && n != kRcPriorityWebFirst) {
      CLI.println(F("用法：rcp 0|1（0=实体优先，1=网页优先）"));
      return;
    }
    if (applyConfigValue("RC_PRIORITY", v)) {
      CLI.printf("已设置控制优先级：%s（用 save 持久化）\n", n == 1 ? "网页优先" : "实体遥控优先");
    } else {
      CLI.println(F("设置失败"));
    }
    return;
  }

  // ---------------- 电机测试 ----------------
  if (strcmp(cmd, "MT") == 0) {
    char *a = strtok_r(nullptr, " \t", &saveptr);
    if (a == nullptr) {
      CLI.println(F("用法：mt <0-3> <油门> <毫秒>  或  mt stop"));
      return;
    }
    cliUpper(a);
    if (strcmp(a, "STOP") == 0) {
      stopMotorTest();
      CLI.println(F("电机测试已停止"));
      return;
    }
    char *thr_s = strtok_r(nullptr, " \t", &saveptr);
    char *ms_s = strtok_r(nullptr, " \t", &saveptr);
    if (thr_s == nullptr || ms_s == nullptr) {
      CLI.println(F("用法：mt <0-3> <油门> <毫秒>  或  mt stop"));
      return;
    }
    if (cliBlockedWhileArmed()) return;
    const int idx = atoi(a);
    const float thr = atof(thr_s);
    const uint32_t ms = (uint32_t)atol(ms_s);
    if (startMotorTest((uint8_t)idx, thr, ms)) {
      CLI.printf("电机 %d：油门 %.2f，持续 %lu ms\n", idx, thr, (unsigned long)ms);
    } else {
      CLI.println(F("测试失败：编号 0~3，油门 0~0.2，时长 50~2000 ms"));
    }
    return;
  }
  if (strcmp(cmd, "MFL") == 0 || strcmp(cmd, "MFR") == 0 ||
      strcmp(cmd, "MRR") == 0 || strcmp(cmd, "MRL") == 0) {
    char *thr_s = strtok_r(nullptr, " \t", &saveptr);
    char *ms_s = strtok_r(nullptr, " \t", &saveptr);
    if (cmd[0] == 'M' && cmd[1] == 'F' && cmd[2] == 'L') cliMotorAlias("左前", 0, thr_s, ms_s);
    else if (cmd[1] == 'F' && cmd[2] == 'R') cliMotorAlias("右前", 1, thr_s, ms_s);
    else if (cmd[1] == 'R' && cmd[2] == 'R') cliMotorAlias("右后", 2, thr_s, ms_s);
    else cliMotorAlias("左后", 3, thr_s, ms_s);
    return;
  }

  // ---------------- 蜂鸣器 ----------------
  if (strcmp(cmd, "BUZZER") == 0) {
    char *v = strtok_r(nullptr, " \t", &saveptr);
    if (v == nullptr) {
      CLI.printf("蜂鸣器：%s\n", isBuzzerMuted() ? "静音" : "开启");
      return;
    }
    cliUpper(v);
    if (strcmp(v, "MUTE") == 0) { setBuzzerMute(true); saveTunings(); CLI.println(F("蜂鸣器已静音")); }
    else if (strcmp(v, "UNMUTE") == 0) { setBuzzerMute(false); saveTunings(); CLI.println(F("蜂鸣器已开启")); }
    else CLI.println(F("用法：buzzer [mute|unmute]"));
    return;
  }
  if (strcmp(cmd, "TO") == 0) {
    char *v = strtok_r(nullptr, " \t", &saveptr);
    if (v == nullptr) { CLI.printf("起飞音效重复次数：%u\n", (unsigned)getTakeoffRepeat()); return; }
    const int n = atoi(v);
    if (n < 1 || n > 10) { CLI.println(F("用法：to <1-10>")); return; }
    setTakeoffRepeat((uint8_t)n);
    saveTunings();
    CLI.printf("起飞音效重复次数已设为 %d\n", n);
    return;
  }

  // ---------------- 解锁 / 上锁 / 重启 ----------------
  if (strcmp(cmd, "ARM") == 0) {
    // 直接放行：不经过 canArm（油门最低位/杆位中位/倾角）检查，也不再受 g_arm_inhibit 阻挡。
    // 仍然保留电机故障（g_motor_fault）这一条硬红线。
    const RcCommand rc = getRcCommand();
    g_cli_arm_request = true;          // 保持解锁请求，否则状态机会立刻按「无请求」上锁
    if (forceArmNow("CLI arm")) {
      CLI.printf("状态：%s（解锁禁止=%s）\n", g_armed ? "已解锁" : "已上锁",
                    cliYesNo(g_arm_inhibit));
      CLI.printf("解锁前被卡住的原因：%s\n", armBlockReason(rc));
      CLI.println(F("注意：油门仍在最低位时电机不会转，推油门才会输出（台架调试请拆桨）"));
    } else {
      CLI.printf("强制解锁失败：%s\n", armBlockReason(rc));
    }
    return;
  }
  if (strcmp(cmd, "DISARM") == 0) {
    g_cli_arm_request = false;
    if (g_armed) {
      forceDisarmNow("CLI disarm");
    } else {
      CLI.println(F("当前已是上锁状态"));
      CLI.printf("顺带清理解锁禁止标志（原=%s）\n", cliYesNo(g_arm_inhibit));
      g_arm_inhibit = false;           // 让下一次 arm 不再被历史故障标志挡住
    }
    return;
  }
  if (strcmp(cmd, "CSC") == 0) {
    armCscStatus();
    return;
  }
  // ---------------- 调试模式：禁用锁定（切换即持久化） ----------------
  if (strcmp(cmd, "DEBUG") == 0) {
    char *v = strtok_r(nullptr, " \t", &saveptr);
    if (v == nullptr) {
      CLI.printf("调试模式：%s（禁用锁定；切换后立即写入 NVS）\n",
                    g_config.debug_mode ? "开启" : "关闭");
      CLI.printf("  解锁禁止=%s   保持锁=%s   电机输出=%s   倾角保护=%s\n",
                    cliYesNo(g_arm_inhibit), cliYesNo(g_arm_latch),
                    cliYesNo(!g_motor_fault),
                    g_config.debug_mode ? "已禁用" : "生效");
      CLI.println(F("  用法：debug on | debug off"));
      return;
    }
    cliUpper(v);
    bool on = false;
    if (strcmp(v, "ON") == 0 || strcmp(v, "1") == 0) on = true;
    else if (strcmp(v, "OFF") == 0 || strcmp(v, "0") == 0) on = false;
    else { CLI.println(F("用法：debug [on|off]")); return; }

    g_config.debug_mode = on ? 1 : 0;
    saveTunings();                        // 默认持久化：不依赖单独的 save
    if (on) {
      CLI.println(F("调试模式已开启：禁用锁定（跳过解锁检查，忽略自动安全上锁）"));
      CLI.println(F("  保留红线：KILL 急停 / 手动 disarm / 电机引脚故障"));
      CLI.println(F("  台架调试请务必拆桨；设置已写入 NVS，重启后仍生效"));
    } else {
      CLI.println(F("调试模式已关闭：恢复正常锁定（解锁检查与自动上锁全部生效）"));
      CLI.println(F("  设置已写入 NVS，重启后仍生效"));
    }
    return;
  }
  if (strcmp(cmd, "KILL") == 0) {
    g_cli_arm_request = false;
    requestKill(FS_KILL);
    CLI.println(F("已请求紧急停止"));
    return;
  }
  if (strcmp(cmd, "REBOOT") == 0) {
    CLI.println(F("正在重启……"));
    Serial.flush();
    delay(50);
    ESP.restart();
    return;
  }

  // ---------------- 调试 ----------------
  if (strcmp(cmd, "I2C") == 0) {
    char *sub = strtok_r(nullptr, " \t", &saveptr);
    if (sub != nullptr) {
      cliUpper(sub);
      if (strcmp(sub, "SCAN") != 0) { CLI.println(F("用法：i2c [scan]")); return; }
    }
    cliI2c();
    return;
  }

  CLI.printf("未知命令：%s（输入 help 查看命令）\n", cmd);
}

// ============================================================================
// 远程 CLI 入口（ESP-NOW 请求 0x40 调用）
// ============================================================================
// 与串口共用同一条执行路径：同一份命令表、同一份输出代码，所以远程看到的
// 文字和串口一字不差。行缓冲上限与串口一致（127 字节）。
bool cliRunCommand(const char *line) {
  if (line == nullptr) return false;
  size_t n = strlen(line);
  if (n == 0) return false;
  char buf[128];
  if (n > sizeof(buf) - 1) n = sizeof(buf) - 1;
  memcpy(buf, line, n);
  buf[n] = '\0';
  cliExecute(buf);
  return true;
}

// ============================================================================
// 对外接口
// ============================================================================
void cliInit() {
  s_cli_len = 0;

  // USB CDC 在主机没读数据时不要阻塞（参考 flix 的 console 初始化）
  // 仅在「S3 + USB CDC 作为 Serial」时可用；UART 模式下 Serial 是 HardwareSerial，没有该方法。
#if SOC_USB_SERIAL_JTAG_SUPPORTED && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif

  CLI.print(kMotd);
  CLI.println();
  CLI.println(F("输入 help 查看命令总览，help <命令> 查看单条详情；参数修改后记得 save"));
  CLI.print(F("> "));
}

void cliUpdate() {
  // 每次最多处理 32 字节：即使有人粘贴长文本，也不会长时间占用主循环
  for (int n = 0; n < 32 && Serial.available() > 0; n++) {
    const char c = (char)Serial.read();

    if (s_cli_skip_lf) {
      s_cli_skip_lf = false;
      if (c == '\n') continue;   // \r\n 的第二个字节，跳过避免执行两次
    }
    if (c == '\r' || c == '\n') {
      s_cli_skip_lf = (c == '\r');
      s_cli_line[s_cli_len] = '\0';
      if (s_cli_len > 0) {
        cliExecute(s_cli_line);
        s_cli_len = 0;
        // 命令里可能包含 NVS 写入等阻塞操作 → 请求主循环重同步时基，避免误报 DT_LIMIT
        g_loop_timing_reset = true;
      }
      CLI.print(F("> "));
      continue;
    }

    if (s_cli_len < (uint8_t)(sizeof(s_cli_line) - 1)) {
      s_cli_line[s_cli_len++] = c;
    } else {
      // 行太长：丢弃并提示
      s_cli_len = 0;
      CLI.println(F("\n错误：命令行过长"));
      CLI.print(F("> "));
    }
  }
}
