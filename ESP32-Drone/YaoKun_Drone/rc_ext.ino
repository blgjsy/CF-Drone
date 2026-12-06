/**
 * @file rc_ext.ino
 * @brief 外部实体遥控接收机（SBUS / ELRS-CRSF 双协议 + 自动识别）与「控制优先级」仲裁
 *
 * 这是从 flix 移植过来的创新点之一：在原有「纯网页遥控」基础上增加实体遥控器输入，
 * 并解决两者同时在线时的冲突——默认 **实体遥控器优先**，可用网页切到「网页优先」。
 *
 * 为什么两种协议都要支持：
 *   火龙果 2.0 只留了一个遥控输入脚（GPIO4，丝印 SBUS）。这个脚在电气上既能接
 *   SBUS 接收机（100000 baud、8E2、电平反相），也能接 ELRS/CRSF 接收机
 *   （420000 baud、8N1）。飞手手上是哪种接收机不确定，所以固件上电后自动试，
 *   试出来就锁定，锁定 3 秒收不到帧再重新试（换接收机不用重刷固件）。
 *
 * 两种协议帧格式：
 *   CRSF：0xC8 | len | type | payload | CRC8(DVB-S2)
 *         - 0x16 通道帧：16 通道 × 11bit
 *         - 0x14 链路统计帧：含上行链路质量（=0 表示已失锁，防止失效保护值顶着）
 *   SBUS：0x0F | 22 字节通道数据 | flags | 0x00  （共 25 字节）
 *         - 16 通道 × 11bit，小端位序
 *         - flags bit2 = frame lost，bit3 = failsafe
 *
 * 特性：
 *   - 坏帧（CRC/帧尾/全 0 通道）直接丢弃，不污染控制回路
 *   - 非阻塞逐字节解析，不影响 500 Hz 控制循环
 *   - 链路丢失（CRSF 质量 0 / SBUS lost 或 failsafe）时不刷新指令时间戳，
 *     让原有 CMD_TIMEOUT 故障保护正常接管
 *   - 未接接收机 / 未使能（kEnableExtRc=0）时自动退化为纯网页遥控
 *
 * @brief 淘宝店: 耀坤智联 https://shop35432590.taobao.com/
 * @brief 哔哩哔哩B站：耀坤智联 ；
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 */

#include "drone_types.h"
#include "config.h"

// 实体遥控解析出的指令（受 g_rcExtMux 保护）
RcCommand g_rc_ext = {0.0f, 0.0f, 0.0f, 0.0f, false, 0};
portMUX_TYPE g_rcExtMux = portMUX_INITIALIZER_UNLOCKED;

// 当前仲裁后的控制来源（仅供遥测/界面显示，单写者）
volatile RcSource g_rc_source = RC_SRC_NONE;

#if kEnableExtRc

#include <HardwareSerial.h>

static HardwareSerial ExtRC(kExtRcUart);

static uint8_t s_buf[32];
static uint8_t s_len = 0;
static uint16_t s_ch[16] = {0};
static bool s_link_active = true;      // 链路是否有效（CRSF 看质量，SBUS 看 lost/failsafe 位）
static uint8_t s_link_quality = 100;   // CRSF 上行链路质量 0~100

// ---- 协议识别状态机 ----
static uint8_t s_proto_try = kExtRcProtoCrsf;  // 当前正在尝试的协议
static uint8_t s_proto_lock = 0;               // 0=未锁定（继续试），1=CRSF，2=SBUS
static uint32_t s_proto_since = 0;             // 本次尝试/切换的时刻
static uint32_t s_last_frame_ms = 0;           // 最后一次有效帧时刻
static uint32_t s_frame_count = 0;             // 有效帧计数（CLI 调试用）
static bool s_uart_ready = false;

// 摇杆方向修正：不同遥控器/接线可能需要取反，按实物调整
static const bool kExtRcInvertRoll = false;
static const bool kExtRcInvertPitch = false;
static const bool kExtRcInvertYaw = false;

// 锁协议后多久没收到帧就重新开始识别（换接收机/接收机断电后重连）
static const uint32_t kExtRcRelockMs = 3000;

// CRC-8-DVB-S2（CRSF 使用，多项式 0xD5，初值 0）
static uint8_t crsfCrc8(const uint8_t *data, int len) {
  uint8_t crc = 0;
  for (int i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// 校验长度字段与 CRC
static bool crsfFrameValid(const uint8_t *buffer, int length) {
  if (length < 5) return false;
  if ((int)buffer[1] + 2 != length) return false;
  return crsfCrc8(buffer + 2, length - 3) == buffer[length - 1];
}

// 1000~2000 μs → [-1, 1]
static float chSigned(uint16_t v) {
  return clampf(((float)v - 1500.0f) / 500.0f, -1.0f, 1.0f);
}

// 1000~2000 μs → [0, 1]
static float chThrottle(uint16_t v) {
  return clampf(((float)v - 1000.0f) / 1000.0f, 0.0f, 1.0f);
}

// 原始 11bit（172~1811）→ 标准 1000~2000 μs，两种协议共用
static uint16_t raw11ToUs(uint16_t raw) {
  int32_t v = (int32_t)raw;
  if (v < 172) v = 172;
  if (v > 1811) v = 1811;
  return (uint16_t)(1000 + (v - 172) * 1000 / (1811 - 172));
}

// ---------------------------------------------------------------------------
// 通道 → RcCommand（AETR：CH1 横滚 / CH2 俯仰 / CH3 油门 / CH4 偏航）
// ---------------------------------------------------------------------------
static void rcApplyChannels() {
  // 通道顺序可配（默认 AETR）；改 config.h 的 kExtRcCh* 即可适配 TAER 等遥控器
  float roll = chSigned(s_ch[kExtRcChRoll]);
  float pitch = chSigned(s_ch[kExtRcChPitch]);
  float thr = chThrottle(s_ch[kExtRcChThrottle]);
  float yaw = chSigned(s_ch[kExtRcChYaw]);

  if (kExtRcInvertRoll) roll = -roll;
  if (kExtRcInvertPitch) pitch = -pitch;
  if (kExtRcInvertYaw) yaw = -yaw;

  if (fabsf(roll) < kExtRcStickDeadband) roll = 0.0f;
  if (fabsf(pitch) < kExtRcStickDeadband) pitch = 0.0f;
  if (fabsf(yaw) < kExtRcStickDeadband) yaw = 0.0f;

  // 解锁通道（默认 CH5）：开关拨到高位 = 请求解锁
  const float armCh = chSigned(s_ch[kExtRcArmChannel]);
  const bool armReq = armCh > kExtRcArmThreshold;

  portENTER_CRITICAL(&g_rcExtMux);
  g_rc_ext.throttle = thr;
  g_rc_ext.roll = roll;
  g_rc_ext.pitch = pitch;
  g_rc_ext.yaw = yaw;
  g_rc_ext.arm_request = armReq;
  g_rc_ext.last_ms = millis();
  portEXIT_CRITICAL(&g_rcExtMux);

  g_sensors.ext_rc_ok = true;
}

// 收到有效帧后的统一收尾：记时间戳、锁定协议、必要时打印一次识别结果
static void rcOnFrame() {
  s_last_frame_ms = millis();
  s_frame_count++;
  if (s_proto_lock == 0) {
    s_proto_lock = s_proto_try;
    Serial.printf("[rc_ext] 识别到 %s 接收机（%ld baud%s），已锁定协议\n",
                  rcProtoLabel(s_proto_lock),
                  (long)((s_proto_lock == kExtRcProtoCrsf) ? kExtRcBaud : kExtRcBaudSbus),
                  (s_proto_lock == kExtRcProtoSbusNInv) ? "，非反相" : "");
    Serial.printf("[rc_ext]   CH1~CH8 = %u %u %u %u %u %u %u %u (us)\n",
                  s_ch[0], s_ch[1], s_ch[2], s_ch[3],
                  s_ch[4], s_ch[5], s_ch[6], s_ch[7]);
  }
}

// ---------------------------------------------------------------------------
// CRSF
// ---------------------------------------------------------------------------
// 解码 22 字节 → 16 通道（每通道 11 bit，原始范围 172~1811 → 1000~2000 μs）
static void crsfDecodeChannels(const uint8_t *p) {
  s_ch[0]  = ((p[0]  | p[1] << 8) & 0x07FF);
  s_ch[1]  = ((p[1] >> 3 | p[2] << 5) & 0x07FF);
  s_ch[2]  = ((p[2] >> 6 | p[3] << 2 | p[4] << 10) & 0x07FF);
  s_ch[3]  = ((p[4] >> 1 | p[5] << 7) & 0x07FF);
  s_ch[4]  = ((p[5] >> 4 | p[6] << 4) & 0x07FF);
  s_ch[5]  = ((p[6] >> 7 | p[7] << 1 | p[8] << 9) & 0x07FF);
  s_ch[6]  = ((p[8] >> 2 | p[9] << 6) & 0x07FF);
  s_ch[7]  = ((p[9] >> 5 | p[10] << 3) & 0x07FF);

  s_ch[8]  = ((p[11] | p[12] << 8) & 0x07FF);
  s_ch[9]  = ((p[12] >> 3 | p[13] << 5) & 0x07FF);
  s_ch[10] = ((p[13] >> 6 | p[14] << 2 | p[15] << 10) & 0x07FF);
  s_ch[11] = ((p[15] >> 1 | p[16] << 7) & 0x07FF);
  s_ch[12] = ((p[16] >> 4 | p[17] << 4) & 0x07FF);
  s_ch[13] = ((p[17] >> 7 | p[18] << 1 | p[19] << 9) & 0x07FF);
  s_ch[14] = ((p[19] >> 2 | p[20] << 6) & 0x07FF);
  s_ch[15] = ((p[20] >> 5 | p[21] << 3) & 0x07FF);

  for (int i = 0; i < 16; i++) s_ch[i] = raw11ToUs(s_ch[i]);
}

// 处理一个完整 CRSF 帧（已过 CRC）
static void crsfHandleFrame(const uint8_t *buffer, int length) {
  const uint8_t type = buffer[2];
  if (type == kExtRcTypeChannels && length == 26) {
    crsfDecodeChannels(buffer + 3);
    if (s_link_active) {
      rcOnFrame();
      rcApplyChannels();
    } else {
      // 链路丢失（如接收机处于「失效保护值」模式仍在发帧）：不刷新时间戳，
      // 让 CMD_TIMEOUT 故障保护正常触发。
      g_sensors.ext_rc_ok = false;
    }
  } else if (type == kExtRcTypeLinkStats && length >= 6) {
    // payload: [0]rssi1 [1]rssi2 [2]uplink_Link_quality ...
    s_link_quality = buffer[5];
    s_link_active = (s_link_quality > 0);
  }
}

// ---------------------------------------------------------------------------
// SBUS
// ---------------------------------------------------------------------------
// 处理一个完整 25 字节 SBUS 帧（帧头/帧尾已在解析器里校验）
static void sbusHandleFrame(const uint8_t *b) {
  uint16_t raw[16];
  bool any = false;
  for (int i = 0; i < 16; i++) {
    const int byte = 1 + (i * 11) / 8;
    const int off = (i * 11) % 8;
    // 11bit 小端位序；最末通道会多读到 flags 字节，但被 &0x07FF 掩掉，无副作用
    const uint32_t v = (uint32_t)b[byte] | ((uint32_t)b[byte + 1] << 8) | ((uint32_t)b[byte + 2] << 16);
    raw[i] = (uint16_t)((v >> off) & 0x07FF);
    if (raw[i] != 0) any = true;
  }
  if (!any) return;   // 全 0 = 无效数据（接收机未对频等）

  // flags：bit2 = frame lost，bit3 = failsafe
  const uint8_t flags = b[23];
  const bool frame_lost = (flags & 0x04) != 0;
  const bool failsafe = (flags & 0x08) != 0;

  for (int i = 0; i < 16; i++) s_ch[i] = raw11ToUs(raw[i]);

  if (frame_lost || failsafe) {
    // 接收机自己判定丢帧/失效保护：不刷新时间戳，交给 CMD_TIMEOUT 处理
    s_link_active = false;
    g_sensors.ext_rc_ok = false;
    return;
  }
  s_link_active = true;
  rcOnFrame();
  rcApplyChannels();
}

static void sbusFeed(uint8_t c) {
  if (s_len == 0 && c != kExtRcSbusHeader) return;   // 找帧头
  if (s_len >= sizeof(s_buf)) s_len = 0;
  s_buf[s_len++] = c;
  if (s_len < 25) return;

  // 帧尾：标准是 0x00，Futaba 会在低半字节带标志位（0x04/0x14/0x24）
  const bool ok = ((s_buf[24] & 0xF0) == 0x00) && (s_buf[0] == kExtRcSbusHeader);
  if (ok) sbusHandleFrame(s_buf);
  s_len = 0;
}

// ---------------------------------------------------------------------------
// CRSF 逐字节解析（与原来一致，只是把「有效帧」的收尾抽成 rcOnFrame）
// ---------------------------------------------------------------------------
static void crsfFeed(uint8_t data) {
  // 找同步字节
  if (s_len == 0 && data != kExtRcSyncByte) return;

  if (s_len >= sizeof(s_buf)) s_len = 0;   // 防御：超长帧
  s_buf[s_len++] = data;

  if (s_len >= 2) {
    const int frameLen = s_buf[1];
    if (frameLen + 2 > (int)sizeof(s_buf)) {   // 非法长度
      s_len = 0;
      return;
    }
    if (s_len >= frameLen + 2) {
      if (crsfFrameValid(s_buf, frameLen + 2)) {
        crsfHandleFrame(s_buf, frameLen + 2);
      }
      s_len = 0;
    }
  }
}

// ---------------------------------------------------------------------------
// 串口（按协议切换波特率/校验/反相）
// ---------------------------------------------------------------------------
static void rcUartStart(uint8_t proto) {
  ExtRC.end();
  const int8_t tx = (kExtRcTxPin >= 0) ? (int8_t)kExtRcTxPin : (int8_t)-1;
  if (proto == kExtRcProtoSbus) {
    // SBUS：100000 baud、8 数据位、偶校验、2 停止位、电平反相
    ExtRC.begin(kExtRcBaudSbus, SERIAL_8E2, kExtRcRxPin, tx, true);
  } else if (proto == kExtRcProtoSbusNInv) {
    // SBUS 非反相：极少数接收机（或中间串了反相器）输出的是「已反相回来」的电平
    ExtRC.begin(kExtRcBaudSbus, SERIAL_8E2, kExtRcRxPin, tx, false);
  } else {
    // CRSF：420000 baud、8N1、电平常规
    ExtRC.begin(kExtRcBaud, SERIAL_8N1, kExtRcRxPin, tx, false);
  }
  s_len = 0;
  s_proto_try = proto;
  s_proto_since = millis();
  s_uart_ready = true;
}

/**
 * @brief 自动识别时的下一个候选配置
 *
 * 顺序：CRSF(420k 8N1) → SBUS(100k 8E2 反相) → SBUS(100k 8E2 非反相) → 回到 CRSF。
 * 加最后一档是因为市面上确有非反相输出的「SBUS」接收机——只有三档全试过，
 * 才能理直气壮地说「线上没有可识别的遥控帧」。
 */
static uint8_t rcNextTry(uint8_t cur) {
  if (cur == kExtRcProtoCrsf) return kExtRcProtoSbus;
  if (cur == kExtRcProtoSbus) return kExtRcProtoSbusNInv;
  return kExtRcProtoCrsf;
}

/** 协议编号 → 显示名（SBUS 反相/非反相都叫 SBUS） */
static const char *rcProtoLabel(uint8_t proto) {
  if (proto == kExtRcProtoCrsf) return "CRSF";
  if (proto == kExtRcProtoSbus || proto == kExtRcProtoSbusNInv) return "SBUS";
  return "none";
}

#endif // kEnableExtRc

// ============================================================================
// 对外接口
// ============================================================================
void rcExtBegin() {
#if kEnableExtRc
  // 先确认串口引脚可用：经典 ESP32 的 GPIO6~11 是 SPI Flash 脚，配成 UART 会立刻死机。
  // TX 允许为 -1（只收不发）：火龙果 2.0 只引出了 RX 一个脚。
  if (!pinExists(kExtRcRxPin) || pinIsSystemBus(kExtRcRxPin)) {
    Serial.printf("[rc_ext] 警告：遥控输入引脚 RX=%d 在当前芯片上不可用，已跳过实体遥控\n",
                  (int)(kExtRcRxPin));
    g_sensors.ext_rc_ok = false;
    return;
  }
  if (kExtRcTxPin >= 0 && (!pinExists(kExtRcTxPin) || pinIsSystemBus(kExtRcTxPin))) {
    Serial.printf("[rc_ext] 警告：遥控 TX=%d 不可用，改为只收不发\n", (int)(kExtRcTxPin));
  }

#if kExtRcProtocol == kExtRcProtoCrsf
  rcUartStart(kExtRcProtoCrsf);
  s_proto_lock = kExtRcProtoCrsf;   // 强制模式：协议名从一开始就正确显示（不等收到帧）
  Serial.printf("[rc_ext] 实体遥控：CRSF（强制）UART%d RX=%d @%ld 8N1\n",
                (int)kExtRcUart, (int)kExtRcRxPin, (long)kExtRcBaud);
#elif kExtRcProtocol == kExtRcProtoSbus
  rcUartStart(kExtRcProtoSbus);
  s_proto_lock = kExtRcProtoSbus;
  Serial.printf("[rc_ext] 实体遥控：SBUS（强制）UART%d RX=%d @%ld 8E2 反相\n",
                (int)kExtRcUart, (int)kExtRcRxPin, (long)kExtRcBaudSbus);
#else
  rcUartStart(kExtRcProtoCrsf);
  Serial.printf("[rc_ext] 实体遥控：自动识别（先试 CRSF @%ld，%lu ms 无帧再试 SBUS @%ld）UART%d RX=%d\n",
                (long)kExtRcBaud, (unsigned long)kExtRcProbeMs, (long)kExtRcBaudSbus,
                (int)kExtRcUart, (int)kExtRcRxPin);
#endif
  // 通道映射打在启动日志里，接线/遥控器顺序不对时一眼能看出来
  Serial.printf("[rc_ext] 通道映射：油门=CH%d 横滚=CH%d 俯仰=CH%d 偏航=CH%d 解锁=CH%d（>%.0f%% 视为解锁）\n",
                (int)kExtRcChThrottle + 1, (int)kExtRcChRoll + 1, (int)kExtRcChPitch + 1,
                (int)kExtRcChYaw + 1, (int)kExtRcArmChannel + 1, kExtRcArmThreshold * 100.0f);
#else
  Serial.println("[rc_ext] disabled (kEnableExtRc=0)");
#endif
}

void rcExtUpdate() {
#if kEnableExtRc
  if (!s_uart_ready) return;

  while (ExtRC.available()) {
    const uint8_t data = (uint8_t)ExtRC.read();
    if (s_proto_try == kExtRcProtoCrsf) {
      crsfFeed(data);
    } else {
      sbusFeed(data);   // SBUS 反相与非反相只是电平不同，帧格式一样
    }
  }

  const uint32_t now = millis();

#if (kExtRcProtocol == kExtRcProtoAuto)
  // 未锁定：按 kExtRcProbeMs 依次试 CRSF → SBUS(反相) → SBUS(非反相)
  if (s_proto_lock == 0 && (now - s_proto_since) >= kExtRcProbeMs) {
    rcUartStart(rcNextTry(s_proto_try));
  }
  // 已锁定但长时间没帧（接收机断电/换型号）：重新开始识别
  else if (s_proto_lock != 0 && (now - s_last_frame_ms) >= kExtRcRelockMs) {
    Serial.printf("[rc_ext] %s 超过 %lu ms 无有效帧，重新开始自动识别\n",
                  rcProtoLabel(s_proto_lock), (unsigned long)kExtRcRelockMs);
    s_proto_lock = 0;
    rcUartStart(kExtRcProtoCrsf);   // 重新从 CRSF 开始试
  }
#endif
  // 强制模式（kExtRcProtocol = 1/2）不做任何切换：飞手已经指定了协议，
  // 让 CMD_TIMEOUT 去报故障，比悄悄换成另一种协议更可诊断。

  // 供遥测/界面显示实体遥控是否在线
  g_sensors.ext_rc_ok = rcExtActive();
#endif
}

bool rcExtActive() {
#if kEnableExtRc
  portENTER_CRITICAL(&g_rcExtMux);
  const uint32_t last = g_rc_ext.last_ms;
  portEXIT_CRITICAL(&g_rcExtMux);
  return (last != 0) && ((millis() - last) < kExtRcTimeoutMs);
#else
  return false;
#endif
}

/**
 * @brief 当前实际使用的遥控协议编号（kExtRcProtoNone/Crsf/Sbus）
 */
uint8_t rcExtProtocolActive() {
#if kEnableExtRc
  return s_proto_lock;
#else
  return kExtRcProtoNone;
#endif
}

/**
 * @brief 协议名字，给遥测/CLI/网页显示用
 */
const char *rcExtProtocolName() {
#if kEnableExtRc
  switch (s_proto_lock) {
    case kExtRcProtoCrsf: return "CRSF";
    case kExtRcProtoSbus:
    case kExtRcProtoSbusNInv: return "SBUS";
    default: return "none";
  }
#else
  return "off";
#endif
}

/**
 * @brief 已收到的有效帧数量（CLI 调试：数字不动说明线没接对/协议不对）
 */
uint32_t rcExtFrameCount() {
#if kEnableExtRc
  return s_frame_count;
#else
  return 0;
#endif
}

/**
 * @brief 读取外部接收机原始通道值（μs），供串口 CLI 的 rc raw 调试命令使用
 * @param out 输出数组
 * @param n   需要的通道数（最多 16）
 * @return true 表示已经收到过通道数据
 */
bool rcExtGetChannels(uint16_t *out, uint8_t n) {
#if kEnableExtRc
  if (out == nullptr || n == 0) return false;
  bool any = false;
  portENTER_CRITICAL(&g_rcExtMux);
  for (uint8_t i = 0; i < n && i < 16; i++) {
    out[i] = s_ch[i];
    if (s_ch[i] != 0) any = true;
  }
  portEXIT_CRITICAL(&g_rcExtMux);
  return any;
#else
  (void)out;
  (void)n;
  return false;
#endif
}

/**
 * @brief 实体遥控输入体检（CLI `rc probe [引脚]`）：先看有没有电平翻转，再逐个参数试收字节
 *
 * 为什么需要它：遥控不动时现象只有一句「收不到帧」，原因却可能差出十万八千里——
 * 信号线插错针、GND 没共地、接收机输出的是 PPM、电平反相不对、波特率不对……
 * 这个体检把「线上有没有数据」和「数据能不能被某组参数解出来」分成两步，
 * 一眼分清是接线问题还是解码参数问题。
 *
 * @param pin_override 要体检的引脚；传 -1 表示用 config.h 里的 kExtRcRxPin。
 *                     怀疑厂家引脚表与实际丝印不符时，可以指定别的脚扫一遍。
 *
 * 注意：整个过程阻塞约 3 秒，期间控制循环暂停；已上锁时电机不会动作。
 */
void rcExtProbe(int pin_override) {
#if kEnableExtRc
  const int rx = (pin_override >= 0) ? pin_override : (int)kExtRcRxPin;
  if (!pinExists(rx) || pinIsSystemBus(rx)) {
    Serial.printf("[probe] 引脚 %d 在当前芯片上不可用（越小越安全，经典 ESP32 请避开 6~11）\n", rx);
    return;
  }

  // ① 电平体检：先停掉 UART，把这个脚当普通输入采样 200 ms
  ExtRC.end();
  s_uart_ready = false;
  pinMode(rx, INPUT_PULLUP);
  delay(2);
  int transitions = 0, high_n = 0, low_n = 0;
  int prev = digitalRead(rx);
  const uint32_t t0 = millis();
  while (millis() - t0 < 200) {
    const int v = digitalRead(rx);
    if (v != prev) transitions++;
    if (v) high_n++; else low_n++;
    prev = v;
    delayMicroseconds(200);
  }
  Serial.printf("[probe] ① GPIO%d 电平采样 200 ms：翻转 %d 次，高 %d / 低 %d\n",
                rx, transitions, high_n, low_n);
  if (transitions == 0) {
    Serial.println(F("[probe]    → 这个脚上完全没有数据在动：查信号线是否接到这一路、GND 是否共地、"));
    Serial.println(F("[probe]      接收机是否真的输出 SBUS（有些型号默认 PPM/PWM）、是否已对频"));
  } else {
    Serial.println(F("[probe]    → 这个脚上有数据在跑，问题在解码参数，看 ② 哪一档能收到字节"));
  }

  // ② 逐参数试收：每组 400 ms，统计字节数并打印首字节
  struct Cand { uint32_t baud; uint32_t cfg; bool invert; const char *name; };
  static const Cand cands[] = {
    { kExtRcBaudSbus, SERIAL_8E2, true,  "SBUS 100k 8E2 反相  " },
    { kExtRcBaudSbus, SERIAL_8E2, false, "SBUS 100k 8E2 非反相" },
    { kExtRcBaudSbus, SERIAL_8N1, false, "     100k 8N1 非反相" },
    { kExtRcBaudSbus, SERIAL_8N1, true,  "     100k 8N1 反相  " },
    { kExtRcBaud,     SERIAL_8N1, false, "CRSF 420k 8N1 非反相" },
    { kExtRcBaud,     SERIAL_8N1, true,  "     420k 8N1 反相  " },
  };
  Serial.println(F("[probe] ② 逐参数试收（每组 400 ms）："));
  for (uint8_t i = 0; i < sizeof(cands) / sizeof(cands[0]); i++) {
    const Cand &c = cands[i];
    ExtRC.begin(c.baud, c.cfg, rx, (kExtRcTxPin >= 0) ? (int8_t)kExtRcTxPin : (int8_t)-1, c.invert);
    delay(5);
    while (ExtRC.available()) (void)ExtRC.read();
    uint32_t n = 0;
    uint8_t first[8] = {0};
    uint8_t fn = 0;
    const uint32_t s0 = millis();
    while (millis() - s0 < 400) {
      while (ExtRC.available()) {
        const uint8_t b = (uint8_t)ExtRC.read();
        if (fn < 8) first[fn++] = b;
        n++;
      }
      delay(1);
    }
    Serial.printf("  %s : %5lu 字节", c.name, (unsigned long)n);
    if (n > 0) {
      Serial.print(F("  首字节 "));
      for (uint8_t k = 0; k < fn; k++) Serial.printf("%02X ", first[k]);
    }
    Serial.println();
  }

  // 收尾：必须恢复到「配置里的接收脚 + 体检前的协议」，否则遥控就彻底不通了。
  // 这里要优先恢复 s_proto_lock（可能是非反相 SBUS 这一档），只按 kExtRcProtocol
  // 恢复会把已经识别成功的非反相接收机又打回反相档，等于体检完反而更坏。
  ExtRC.end();
  s_uart_ready = false;
  s_last_frame_ms = 0;
  uint8_t restore = s_proto_lock;
  if (restore == kExtRcProtoNone) {
    restore = (kExtRcProtocol == kExtRcProtoSbus) ? kExtRcProtoSbus : kExtRcProtoCrsf;
  }
  s_proto_try = restore;
  rcUartStart(restore);
  Serial.printf("[probe] 体检结束，接收脚已恢复为 GPIO%d（协议 %s）\n",
                (int)kExtRcRxPin, rcProtoLabel(restore));
#else
  (void)pin_override;
  Serial.println(F("[probe] 实体遥控未启用（kEnableExtRc=0）"));
#endif
}
