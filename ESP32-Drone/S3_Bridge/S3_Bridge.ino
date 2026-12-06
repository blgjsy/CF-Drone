// ============================================================================
// S3_Bridge.ino —— ESP32-S3 接收机 / 桥接固件（串口 <-> ESP-NOW 双向直通）
// ============================================================================
// 职责：只搬字节，不改字节。
//   · 电脑串口收到 'A' 请求帧（250 字节）→ 原样 esp_now_send 给无人机
//   · 无人机回执 'B' 帧（250 字节）→ 原样写到电脑串口
//   · 不在中间加包头、序号、转义、CRC —— ESP-NOW 单包上限就是 250 字节，
//     本协议刚好占满，多一个字节就会被底层拒发。
//
// 校验与签名由两端自己做（PC 生成、无人机验证；回执同理），桥接既不懂也不需要懂，
// 这样桥接固件可以做到极小，也永远不会因为校验实现不一致而误伤数据。
//
// 对端 MAC 的处理：
//   · 第一次上电没有记录 → 用广播地址发送（FF:FF:FF:FF:FF:FF）
//   · 无人机回执到达时把源 MAC 记进 NVS，此后改为单播
//   · 想换无人机（换板子）时：串口 CLI 里执行 bridge_forget 那一段见 README，
//     本固件没有命令通道，最简单的办法是短接 GPIO0 上电 3 秒清空（见下）
//
// 串口选择：
//   · 编译选项 USB CDC On Boot = Enabled → 电脑接 USB 口，走 Serial
//   · 未启用 → 电脑接板载 UART-USB 口，走 Serial0（默认 115200）
//   两个口都会监听，谁先收到合法帧谁就是「上行口」，回执从同一个口回。
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// ---------------------------------------------------------------- 协议常量
// 只用到「帧长」与「包类型」两件事：桥接不校验内容。
static const size_t kFrameSize = 250;
static const uint8_t kPktRequest = 'A';
static const uint8_t kPktReply = 'B';
static const uint8_t kOffType = 0;

// ---------------------------------------------------------------- 配置
static const uint32_t kBaud = 115200;  // 之前写成 uint16_t，115200 被截成 49664
static const uint8_t kDefaultChannel = 1;      // 无人机 AP 默认信道（WiFi.softAP 未指定 = 1）
static const uint8_t kClearPin = 0;            // 上电按住 GPIO0 = 清空已学到的对端
static const size_t kRxQueueDepth = 4;

// 两种口同时伺候：板子上的 UART-USB（CH340，GPIO43/44）和芯片原生 USB CDC。
// 有的 S3 板只引出一个，有的两个都有；都开着的代价只是多占两个引脚。
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define HAS_USB_CDC 1
static Stream& usbPort = Serial;          // 原生 USB CDC（HWCDC，只能当 Stream 用）
#else
#define HAS_USB_CDC 0
#endif
static HardwareSerial& uartPort = Serial0;  // 板载 UART-USB（GPIO43/44）

// ---------------------------------------------------------------- 状态
static Preferences s_prefs;
static uint8_t s_peer[6] = {0};
static bool s_peerKnown = false;
static uint8_t s_channel = kDefaultChannel;

static uint8_t s_broadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static QueueHandle_t s_rxQueue = nullptr;   // 无人机 → 电脑 的回执

static uint32_t s_toDrone = 0;
static uint32_t s_toPc = 0;
static uint32_t s_badHead = 0;
static uint32_t s_sendFail = 0;

struct RxItem {
    uint8_t frame[kFrameSize];
};

// ---------------------------------------------------------------- 串口分帧
// 滑动重同步：找 'A'/'B' + 0x00 开头，攒满 250 字节；头不对就丢 1 字节继续找。
// 电脑上电、串口打开时很容易读到半截数据，所以必须能在字节流中间重新对齐。
class FrameReader {
public:
    bool feed(uint8_t byte, uint8_t* out) {
        if (!collecting_) {
            if (byte == kPktRequest || byte == kPktReply) {
                collecting_ = true;
                buf_[0] = byte;
                len_ = 1;
            }
            return false;
        }
        buf_[len_++] = byte;
        if (len_ < kFrameSize) return false;

        // 攒满一帧：头必须对（类型 + 第 2 字节 0x00），否则丢 1 字节重找
        if (buf_[1] != 0x00) {
            ++badHead_;
            memmove(buf_, buf_ + 1, kFrameSize - 1);
            len_ = kFrameSize - 1;
            return false;
        }
        memcpy(out, buf_, kFrameSize);
        collecting_ = false;
        len_ = 0;
        return true;
    }

    uint32_t badHead() const { return badHead_; }
    void reset() { collecting_ = false; len_ = 0; }

private:
    uint8_t buf_[kFrameSize] = {0};
    size_t len_ = 0;
    bool collecting_ = false;
    uint32_t badHead_ = 0;
};

static FrameReader s_readerMain;
static FrameReader s_readerAux;

// ---------------------------------------------------------------- ESP-NOW
static void addPeerIfNeeded(const uint8_t* mac) {
    if (esp_now_is_peer_exist(mac)) return;
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = s_channel;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
}

static void forwardToDrone(const uint8_t* frame) {
    const uint8_t* target = s_peerKnown ? s_peer : s_broadcast;
    addPeerIfNeeded(target);
    if (esp_now_send(target, frame, kFrameSize) == ESP_OK) {
        ++s_toDrone;
    } else {
        ++s_sendFail;
    }
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    const uint8_t* mac = (info != nullptr) ? info->src_addr : nullptr;
#else
static void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
#endif
    if (mac == nullptr || data == nullptr || len != (int)kFrameSize) return;
    if (data[kOffType] != kPktReply) return;   // 只转发回执

    // 第一次见到无人机：记住 MAC，之后改单播（省电也少打扰同一信道的其他设备）
    if (!s_peerKnown) {
        memcpy(s_peer, mac, sizeof(s_peer));
        s_peerKnown = true;
        s_prefs.begin("bridge", false);
        s_prefs.putBytes("peer", s_peer, sizeof(s_peer));
        s_prefs.end();
    }

    if (s_rxQueue == nullptr) return;
    RxItem item;
    memcpy(item.frame, data, kFrameSize);
    xQueueSend(s_rxQueue, &item, 0);
}

// ---------------------------------------------------------------- 输出到电脑
static void writeToPc(const uint8_t* frame) {
    uartPort.write(frame, kFrameSize);
#if HAS_USB_CDC
    usbPort.write(frame, kFrameSize);
#endif
    ++s_toPc;
}

// 一个字节同时喂给「帧解析」和「文本命令行」：帧是二进制，文本是 PING/STATUS
static char s_textLine[48];
static size_t s_textLen = 0;
static bool feedByte(uint8_t b, uint8_t* frame, int /*port*/) {
    if (b == '\r' || b == '\n') {
        s_textLine[s_textLen] = 0;
        if (s_textLen > 0) handleLocalLine(s_textLine);
        s_textLen = 0;
    } else if (b >= 0x20 && b < 0x7F && s_textLen + 1 < sizeof(s_textLine)) {
        s_textLine[s_textLen++] = (char)b;
    } else {
        s_textLen = 0;  // 混进二进制就丢弃这半个文本
    }
    return s_readerMain.feed(b, frame) || s_readerAux.feed(b, frame);
}

// 本地文本命令（不经过空中链路，用来确认口和固件是活的）
static void handleLocalLine(const char* line) {
    if (strcasecmp(line, "PING") == 0 || strcasecmp(line, "AT") == 0) {
        uartPort.print(F("[bridge] PONG\r\n"));
#if HAS_USB_CDC
        usbPort.print(F("[bridge] PONG\r\n"));
#endif
    } else if (strcasecmp(line, "STATUS") == 0) {
        printBanner(uartPort);
#if HAS_USB_CDC
        printBanner(usbPort);
#endif
    }
}

// ---------------------------------------------------------------- 初始化
static void loadConfig() {
    s_prefs.begin("bridge", true);
    const size_t n = s_prefs.getBytes("peer", s_peer, sizeof(s_peer));
    s_peerKnown = (n == sizeof(s_peer));
    s_channel = s_prefs.getUChar("ch", kDefaultChannel);
    s_prefs.end();

    if (digitalRead(kClearPin) == LOW) {
        // 上电按住 GPIO0：清空对端记录（换无人机时用，不需要额外的命令通道）
        s_peerKnown = false;
        memset(s_peer, 0, sizeof(s_peer));
        s_prefs.begin("bridge", false);
        s_prefs.remove("peer");
        s_prefs.end();
        Serial.println(F("[bridge] GPIO0 被按住：已清空对端记录"));
    }
}

static void printBanner(Print& out) {
    uint8_t mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    out.printf("\r\n[bridge] ESP32-S3 串口<->ESP-NOW 直通  协议 250B\r\n");
    out.printf("[bridge] 本机 MAC %02X:%02X:%02X:%02X:%02X:%02X  信道 %u  对端 %s\r\n", mac[0],
               mac[1], mac[2], mac[3], mac[4], mac[5], (unsigned)s_channel,
               s_peerKnown ? "已学习" : "未学习（先广播）");
    if (s_peerKnown) {
        out.printf("[bridge] 对端 MAC %02X:%02X:%02X:%02X:%02X:%02X\r\n", s_peer[0], s_peer[1],
                   s_peer[2], s_peer[3], s_peer[4], s_peer[5]);
    }
    out.printf("[bridge] 波特率 %u：open COMx %u\r\n", (unsigned)kBaud, (unsigned)kBaud);
}

void setup() {
    pinMode(kClearPin, INPUT_PULLUP);

    // 先把两个口都打开并立刻报一句，这样「板子活着但后面卡住」也能看出来
    uartPort.begin(kBaud);
    uartPort.print(F("\r\n[bridge] boot (uart)\r\n"));
#if HAS_USB_CDC
    Serial.begin(kBaud);  // CDC 模式下 Serial 才是 USB；此时 Serial0 是 UART
    usbPort.print(F("[bridge] boot (usb)\r\n"));
#endif
    delay(200);

    loadConfig();

    // S3 只做桥接，不连任何 AP、不开热点；固定信道等无人机
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(s_channel, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
        uartPort.println(F("[bridge] esp_now_init 失败"));
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);
    addPeerIfNeeded(s_broadcast);
    if (s_peerKnown) addPeerIfNeeded(s_peer);

    s_rxQueue = xQueueCreate(kRxQueueDepth, sizeof(RxItem));

    printBanner(uartPort);
#if HAS_USB_CDC
    printBanner(usbPort);
#endif
}

void loop() {
    uint8_t frame[kFrameSize];

    // 1) 电脑 → 无人机（两个口都收）
    int n = 0;
    while (n < 256 && uartPort.available() > 0) {
        const int b = uartPort.read();
        if (b < 0) break;
        ++n;
        if (feedByte((uint8_t)b, frame, 0)) {
            if (frame[kOffType] == kPktRequest) forwardToDrone(frame);
        }
    }
#if HAS_USB_CDC
    n = 0;
    while (n < 256 && usbPort.available() > 0) {
        const int b = usbPort.read();
        if (b < 0) break;
        ++n;
        if (feedByte((uint8_t)b, frame, 1)) {
            if (frame[kOffType] == kPktRequest) forwardToDrone(frame);
        }
    }
#endif

    // 2) 无人机 → 电脑
    RxItem item;
    while (xQueueReceive(s_rxQueue, &item, 0) == pdTRUE) {
        writeToPc(item.frame);
    }
}
