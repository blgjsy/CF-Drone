// ESP-NOW 上位机（PC 端）
//
// 交互式命令行：串口接到 ESP32-S3 桥接板，或者切到内置的模拟无人机（不需要硬件）
// 跑通协议层。协议格式见 docs/protocol.md，编解码/校验/签名在 src/protocol.cpp。
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <chrono>
#include <map>
#include <mutex>
#include <thread>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "console_utf8.h"
#include "drone_sim.h"
#include "link.h"
#include "logger.h"
#include "loopback_transport.h"
#include "md5.h"
#include "params.h"
#include "protocol.h"
#include "selftest.h"
#include "telemetry.h"
#include "serial_transport.h"

namespace {

struct App {
    el::Codec pcCodec;
    el::Codec droneCodec;
    el::LoopbackTransport pcLoop;
    el::LoopbackTransport droneLoop;
    el::SerialTransport serial;

    std::unique_ptr<el::Link> link;
    std::unique_ptr<el::DroneSim> sim;

    // 会话日志：启动时自动在 logs/ 下建文件，命令/回执/帧全部落盘
    el::Logger log;

    bool useSerial = false;
    bool monitor = false;
    int attempts = 3;
    int timeoutMs = 300;

    // 配对过程中由 pair start 取回的 8 字节挑战；pair confirm 直接把它连同应答一起送回去
    // （固件会核对挑战是不是自己刚发的，所以不能写死一个常量）
    std::vector<uint8_t> pairChallenge;
};

std::string toHex(const std::vector<uint8_t>& data, std::size_t limit = 256) {
    const std::size_t n = data.size() < limit ? data.size() : limit;
    std::string out;
    out.reserve(n * 3);
    static const char* kHex = "0123456789ABCDEF";
    for (std::size_t i = 0; i < n; ++i) {
        out.push_back(kHex[(data[i] >> 4) & 0x0F]);
        out.push_back(kHex[data[i] & 0x0F]);
        out.push_back(' ');
    }
    if (!out.empty()) out.pop_back();
    if (data.size() > n) out += " …";
    return out;
}

std::string toText(const std::vector<uint8_t>& data) {
    std::string out;
    for (uint8_t b : data) {
        if (b >= 0x20 && b < 0x7F) {
            out.push_back((char)b);
        } else {
            out.push_back('.');
        }
    }
    return out;
}

// 由 main() 打开日志后指向 App::log；nullptr = 不记日志
el::Logger* g_log = nullptr;

void printReply(const el::Link::Reply& reply) {
    if (reply.ok) {
        std::printf("  请求ID=0x%04X  成功  结果=%s  尝试=%d  用时=%.0f ms\n", (unsigned)reply.requestId,
                    el::resultName(reply.result), reply.attempts, reply.elapsedMs);
    } else {
        // 超时/无回执时没有「结果码」，别把它印成 结果=OK 再配一句「等待回执超时」
        std::printf("  请求ID=0x%04X  失败  尝试=%d  用时=%.0f ms\n", (unsigned)reply.requestId,
                    reply.attempts, reply.elapsedMs);
    }
    if (!reply.error.empty()) std::printf("  说明：%s\n", reply.error.c_str());
    if (!reply.body.empty()) {
        std::printf("  内容 %zu 字节：%s\n", reply.body.size(), toText(reply.body).c_str());
        if (reply.body.size() > 0) std::printf("  十六进制：%s\n", toHex(reply.body).c_str());
    }

    // 落盘：回执原文（内容用十六进制，避免不可见字节丢信息）
    if (g_log != nullptr) {
        char head[192];
        if (reply.ok) {
            std::snprintf(head, sizeof(head),
                          "请求ID=0x%04X 类型=0x%02X 结果=%s 尝试=%d 用时=%.0fms 内容=%zuB",
                          (unsigned)reply.requestId, (unsigned)reply.typeCode,
                          el::resultName(reply.result), reply.attempts, reply.elapsedMs,
                          reply.body.size());
        } else {
            std::snprintf(head, sizeof(head),
                          "请求ID=0x%04X 类型=0x%02X 无回执 尝试=%d 用时=%.0fms",
                          (unsigned)reply.requestId, (unsigned)reply.typeCode, reply.attempts,
                          reply.elapsedMs);
        }
        g_log->line("回执", head);
        if (!reply.error.empty()) g_log->line("回执说明", reply.error);
        if (!reply.body.empty()) g_log->line("回执内容", toHex(reply.body, 512));
    }
}

void printFrame(const el::Frame& frame) {
    std::printf("[帧] %s 设备=0x%06X 协议=%s 请求ID=0x%04X 类型=%s 结果=%s 内容=%zu B\n",
                frame.type == el::PktType::Request ? "请求" : "回执", (unsigned)(frame.deviceId & 0xFFFFFF),
                frame.protocol, (unsigned)frame.requestId, el::reqTypeName(frame.typeCode),
                el::resultName(frame.result), frame.body.size());
    if (g_log != nullptr) {
        char row[192];
        std::snprintf(row, sizeof(row),
                      "[帧] %s 设备=0x%06X 协议=%s 请求ID=0x%04X 类型=%s 结果=%s 内容=%zuB",
                      frame.type == el::PktType::Request ? "请求" : "回执",
                      (unsigned)(frame.deviceId & 0xFFFFFF), frame.protocol, (unsigned)frame.requestId,
                      el::reqTypeName(frame.typeCode), el::resultName(frame.result), frame.body.size());
        g_log->line("帧", row);
    }
}

// ---- 远程 CLI（0x40/0x41）的分片收集 ----
// 分片可能比 0x40 的回执先到（固件发完回执立刻推），所以这里按序号先存，收齐再拼。
std::mutex g_chunkMutex;
std::map<uint16_t, std::string> g_chunkStore;

void collectCliChunk(const el::Frame& frame) {
    if (frame.type != el::PktType::Reply || frame.typeCode != el::kReqCliChunk) return;
    if (frame.body.size() < 3) return;
    const uint16_t seq = frame.body[0];
    const std::size_t len = frame.body[1];
    const std::size_t avail = frame.body.size() - 2;
    const std::size_t take = len < avail ? len : avail;
    std::lock_guard<std::mutex> lock(g_chunkMutex);
    g_chunkStore[seq] = std::string(reinterpret_cast<const char*>(frame.body.data() + 2), take);
}

void rebuildLink(App& app) {
    if (app.link) app.link->stop();
    el::Transport* transport = app.useSerial ? static_cast<el::Transport*>(&app.serial)
                                             : static_cast<el::Transport*>(&app.pcLoop);
    app.link = std::make_unique<el::Link>(app.pcCodec, transport);
    app.link->setFrameHandler([&app](const el::Frame& frame) {
        collectCliChunk(frame);
        if (app.monitor) printFrame(frame);  // 抓当前值，monitor on/off 立刻生效
    });
    app.link->start();
}

// listPorts() 形如 "COM7(\\Device\\Serial20)COM6(\\Device\\Serial2)"：只保留括号外的名字
static std::vector<std::string> splitPorts(const std::string& text) {
    std::vector<std::string> out;
    std::string cur;
    bool inParen = false;
    const auto flush = [&]() {
        if (!cur.empty()) out.push_back(cur);
        cur.clear();
    };
    for (const char c : text) {
        if (c == '(') {
            flush();
            inParen = true;
        } else if (c == ')') {
            inParen = false;
        } else if (inParen) {
            continue;
        } else if (c == ' ' || c == '\t' || c == '\r') {
            flush();
        } else if (c == '\n') {
            flush();
        } else {
            cur.push_back(c);
        }
    }
    flush();
    return out;
}

// 往一个可疑的 S3 口发一帧 PING：桥接板会把它透传到无人机，回执再透传回来。
// 能收到 'B' 帧 = 这个口就是接收机、而且空中链路双向通。
static bool airPing(const std::string& port, el::Codec& codec, double* elapsedMs, std::string* err) {
    el::SerialTransport t;
    if (!t.open(port, 115200, err)) return false;
    bool ok = false;
    {
        el::Link link(codec, &t);
        link.start();
        const el::Link::Reply reply = link.request(el::kReqPing, {}, 1, 500);
        ok = reply.ok;
        if (elapsedMs != nullptr) *elapsedMs = reply.elapsedMs;
        if (!ok && err != nullptr) *err = reply.error;
        link.stop();
    }
    t.close();
    return ok;
}

void printHelp() {
    std::printf(
        "ESP-NOW 上位机 —— 命令一览\n"
        "  help                     显示本帮助\n"
        "  ports                    列出本机串口\n"
        "  open <COMx> [波特率]      打开串口（默认 115200），之后走真实链路\n"
        "  close                    关闭串口，切回内置模拟链路\n"
        "  sim on|off               启动/停止内置模拟无人机（走环回，不需要硬件）\n"
        "  sim loss <0-100>          模拟回执丢失比例（%%）\n"
        "  sim delay <ms>            模拟回执延迟（毫秒）\n"
        "  dev <3或6位十六进制>       设置本端设备 ID（如 40 08 A1 写作 4008A1）\n"
        "  proto <10位ASCII>          设置协议 ID\n"
        "  key <32位十六进制>         设置 16 字节共享密钥（两端必须一致）\n"
        "  attempts <n>             没有回执时的重发次数（草稿要求 3，范围 1..3）\n"
        "  timeout <ms>             单次等待回执超时（默认 300）\n"
        "  monitor on|off           打印收到的每一个帧\n"
        "  probe                    逐个 COM 口探测：哪个是主控（读 MAC）、哪个是 S3 接收机\n"
        "  log on|off|path          会话日志开关 / 查看日志与遥测文件路径（启动即自动记录）\n"
        "  stats                    收发统计\n"
        "  ids                      请求 ID 池状态（最近 10 条 + 在途）\n"
        "  ping                     打通性测试（内容带 4 字节运行时长）\n"
        "  status                   取无人机状态\n"
        "  ver                      取固件版本\n"
        "  arm | disarm             解锁 / 上锁\n"
        "  motor <0-3> <0-1000> <ms> 电机测试\n"
        "  telem                    取一次结构化遥测（数值，中文排版在本地）\n"
        "  watch [秒]               连续采遥测（5Hz，默认 5 秒，同时落盘曲线）\n"
        "  params                   列出全部参数（当前值 + 默认值 + 范围）\n"
        "  cli <命令>                远程执行无人机 CLI（如 cli st / cli imu raw / cli arm）\n"
        "  get <名字|0xID>           读一个参数\n"
        "  set <名字|0xID> <值>      写一个参数（先做本地范围检查）\n"
        "  pair start|confirm|status 首次配对（只有串口 CLI 能做，窗口里不提供）\n"
        "  param <名字>              读参数（旧接口，内容为原始文本）\n"
        "  setparam <名字> <值>       写参数（旧接口）\n"
        "  send <类型码十六进制> [内容十六进制]  发任意请求\n"
        "  selftest                 跑内置自检（编解码/校验/签名/重发/去重）\n"
        "  quit                     退出\n");
}

bool parseU8(const std::string& text, uint8_t* out) {
    char* end = nullptr;
    const long v = std::strtol(text.c_str(), &end, 16);
    if (end == text.c_str() || v < 0 || v > 0xFF) return false;
    *out = (uint8_t)v;
    return true;
}

bool parseUInt(const std::string& text, long* out) {
    char* end = nullptr;
    const long v = std::strtol(text.c_str(), &end, 10);
    if (end == text.c_str()) return false;
    *out = v;
    return true;
}

std::vector<uint8_t> bodyFromText(const std::string& text) {
    return std::vector<uint8_t>(text.begin(), text.end());
}

void appendBE16(std::vector<uint8_t>* body, uint16_t value) {
    body->push_back((uint8_t)((value >> 8) & 0xFF));
    body->push_back((uint8_t)(value & 0xFF));
}

void sendSimple(App& app, uint8_t typeCode, const std::vector<uint8_t>& body = {}) {
    if (!app.link) {
        std::printf("链路还没有建立\n");
        return;
    }
    const el::Link::Reply reply = app.link->request(typeCode, body, app.attempts, app.timeoutMs);
    printReply(reply);
}


void appendF32LE(std::vector<uint8_t>* out, float v) {
    uint8_t raw[4];
    std::memcpy(raw, &v, 4);
    out->insert(out->end(), raw, raw + 4);
}

float readF32LE(const std::vector<uint8_t>& body, std::size_t offset) {
    float v = 0.0f;
    if (offset + 4 > body.size()) return v;
    std::memcpy(&v, body.data() + offset, 4);
    return v;
}

// 遥测快照 → 多行中文（排版在 PC 端做，固件只给数字）
void printTelemetry(const el::Telemetry& t) {
    const char* armed = el::teleHasFlag(t, el::kTeleArmed) ? "已解锁" : "已上锁";
    std::printf("  姿态   横滚 %+7.2f°   俯仰 %+7.2f°   偏航 %+7.2f°\n", (double)t.roll, (double)t.pitch,
                (double)t.yaw);
    std::printf("  角速度 %+7.1f   %+7.1f   %+7.1f °/s\n", (double)t.gx, (double)t.gy, (double)t.gz);
    std::printf("  电压 %.2fV   高度 %.2fm（气压 %.2fm / 激光 %.2fm）   磁航向 %.1f°\n", (double)t.batV,
                (double)t.altM, (double)t.baroAltM, (double)t.tofM, (double)t.magHeading);
    std::printf("  光流 %.2f / %.2f m/s   油门 %u‰   电机 %u %u %u %u\n", (double)t.flowVx, (double)t.flowVy,
                (unsigned)t.throttle, (unsigned)t.motor[0], (unsigned)t.motor[1], (unsigned)t.motor[2],
                (unsigned)t.motor[3]);
    std::printf("  状态 %s  %s  遥控 %s  滤波 %s  失效保护 %s  堆 %uKB  IMU %ums  运行 %us  周期 %uus\n", armed,
                el::teleModeName(t.mode), el::teleRcSourceName(t.rcSource), el::teleFilterName(t.filter),
                el::teleFailsafeName(t.failsafe), (unsigned)t.heapFreeKb, (unsigned)t.imuAgeMs,
                (unsigned)t.uptimeS, (unsigned)t.loopUs);
}

std::string telemetryLogLine(const el::Telemetry& t) { return el::telemetryCsvLine(t); }

// 参数回执解析：[u16 start][u16 count][ (u16 id, f32 value) ... ]
struct ParamPage {
    uint16_t start = 0;
    uint16_t count = 0;
    std::vector<std::pair<uint16_t, float>> items;
};

bool parseParamPage(const std::vector<uint8_t>& body, ParamPage* page) {
    if (body.size() < 4) return false;
    page->start = (uint16_t)(((uint16_t)body[0] << 8) | body[1]);
    page->count = (uint16_t)(((uint16_t)body[2] << 8) | body[3]);
    page->items.clear();
    std::size_t off = 4;
    for (uint16_t i = 0; i < page->count; ++i) {
        if (off + 6 > body.size()) return false;
        const uint16_t id = (uint16_t)(((uint16_t)body[off] << 8) | body[off + 1]);
        const float value = readF32LE(body, off + 2);
        page->items.push_back({id, value});
        off += 6;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    // 第一步就把控制台切成 UTF-8：中文 Windows 默认 936(GBK)，否则下面所有中文都会乱码
    el::initConsoleUtf8();

    App app;
    app.pcLoop.setName("pc");
    app.droneLoop.setName("drone");
    el::LoopbackTransport::pair(&app.pcLoop, &app.droneLoop);

    el::DeviceIdentity identity;
    identity.deviceId = el::kDefaultDeviceId;
    std::strncpy(identity.protocol, "0000000001", el::kLenProtocol);
    app.pcCodec.setIdentity(identity);
    app.droneCodec.setIdentity(identity);

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            printHelp();
            return 0;
        }
        if (arg == "--selftest") {
            std::string report;
            const int failed = el::runSelfTests(&report);
            std::printf("%s", report.c_str());
            return failed == 0 ? 0 : 1;
        }
        if (arg == "--diag") {
            const el::ConsoleEncodingInfo enc = el::consoleEncodingInfo();
            std::printf("espnow_link 诊断\n");
            if (enc.hasConsole) {
                std::printf("  控制台：已连接，输出代码页 %u -> %u（65001 = UTF-8）\n", enc.before, enc.after);
                if (enc.after != 65001u) {
                    std::printf("  注意：切换没成功，中文可能仍然乱码\n");
                }
            } else {
                std::printf("  控制台：无（输出被重定向或本进程没有控制台），按 UTF-8 原样输出\n");
            }
            std::printf("  日志目录：logs（启动时自动创建，UTF-8 + BOM）\n");
            std::printf("  设备 ID：0x%08X  协议 ID：0000000001\n", (unsigned)el::kDefaultDeviceId);
            std::printf("  默认重发：%d 次  单次超时：%d ms\n", app.attempts, app.timeoutMs);
            return 0;
        }
    }

    std::printf("ESP-NOW 上位机 v1.0  —— 协议 250 字节定长，输入 help 看命令\n");
    std::printf("当前链路：内置模拟（sim on 启动模拟无人机；open COMx 切到串口）\n");

    // 日志自动落盘：启动即开，不需要用户记得加参数
    std::string logError;
    app.log.setTelemetryHeader("time," + el::telemetryCsvHeader());
    if (app.log.open("logs", &logError)) {
        g_log = &app.log;
        app.log.line("会话", "启动 espnow_link v1.0");
        std::printf("日志：%s\n", app.log.path().c_str());
    } else {
        std::printf("日志：打开失败（%s），本次不落盘\n", logError.c_str());
    }

    rebuildLink(app);

    std::string line;
    while (true) {
        std::printf("> ");
        std::fflush(stdout);
        if (!std::getline(std::cin, line)) break;

        std::istringstream iss(line);
        std::string cmd;
        if (!(iss >> cmd)) continue;
        if (cmd[0] == '#') continue;

        std::string a1, a2, a3;
        iss >> a1 >> a2 >> a3;
        if (g_log != nullptr) g_log->line("命令", line);

        if (cmd == "quit" || cmd == "exit" || cmd == "q") {
            break;
        } else if (cmd == "help" || cmd == "?") {
            printHelp();
        } else if (cmd == "ports") {
            std::printf("%s\n", el::SerialTransport::listPorts().c_str());
        } else if (cmd == "probe") {
            const std::vector<std::string> ports = splitPorts(el::SerialTransport::listPorts());
            if (ports.empty()) {
                std::printf("没有可用串口\n");
                continue;
            }
            std::string dronePort, recvPort, mac;
            for (const std::string& port : ports) {
                el::SerialTransport probe;
                std::string err;
                if (!probe.open(port, 115200, &err)) {
                    std::printf("%-6s 打不开：%s\n", port.c_str(), err.c_str());
                    continue;
                }
                unsigned char buf[256];
                // 一开串口板子通常会被 DTR/RTS 复位，先等它启动完再说话
                std::this_thread::sleep_for(std::chrono::milliseconds(2000));
                for (int i = 0; i < 6; ++i) probe.read(buf, sizeof(buf), 20);
                const char req[] = "espnow\r\n";
                probe.write(reinterpret_cast<const unsigned char*>(req), sizeof(req) - 1);
                std::string text;
                int idle = 0;
                for (int waited = 0; waited < 1200; waited += 20) {
                    const int n = probe.read(buf, sizeof(buf), 20);
                    if (n > 0) {
                        text.append(reinterpret_cast<const char*>(buf), (std::size_t)n);
                        idle = 0;
                    } else {
                        idle += 20;
                        if (!text.empty() && idle >= 160) break;
                    }
                }
                probe.close();

                if (text.find("本机 MAC") != std::string::npos) {
                    dronePort = port;
                    // 任意位置找一个 "XX:XX:XX:XX:XX:XX"
                    const auto isHex = [](char c) {
                        return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
                    };
                    for (std::size_t i = 0; i + 17 <= text.size(); ++i) {
                        bool ok = true;
                        for (int k = 0; k < 17 && ok; ++k) {
                            const char c = text[i + (std::size_t)k];
                            ok = (k % 3 == 2) ? (c == ':') : isHex(c);
                        }
                        if (ok) {
                            mac = text.substr(i, 17);
                            break;
                        }
                    }
                    std::printf("%-6s  主控（无人机 ESP32）%s\n", port.c_str(),
                                mac.empty() ? "" : ("MAC " + mac).c_str());
                } else if (text.find("[bridge]") != std::string::npos) {
                    recvPort = port;
                    std::printf("%-6s  接收机（ESP32-S3 桥接）\n", port.c_str());
                } else if (text.find("YaoKun") != std::string::npos) {
                    dronePort = port;
                    std::printf("%-6s  主控（没配对，但 CLI 在）\n", port.c_str());
                } else if (text.empty()) {
                    // 桥接板不会对本地串口回话，发一帧 PING 看能不能转回来
                    double ms = 0.0;
                    std::string airErr;
                    if (airPing(port, app.pcCodec, &ms, &airErr)) {
                        recvPort = port;
                        std::printf("%-6s  接收机（PING 往返 %.0f ms，空中链路通）\n", port.c_str(), ms);
                    } else {
                        std::printf("%-6s  无回应（PING 也没回：%s）\n", port.c_str(), airErr.c_str());
                    }
                } else {
                    std::string first = text.substr(0, 70);
                    for (char& c : first) {
                        if (c == '\r' || c == '\n') c = ' ';
                    }
                    std::printf("%-6s  有回话但不是主控格式：\"%s\"（%u 字节）\n", port.c_str(),
                                first.c_str(), (unsigned)text.size());
                }
            }
            std::printf("\n建议：接收机口 = %s，主控口 = %s%s\n",
                        recvPort.empty() ? "(未识别)" : recvPort.c_str(),
                        dronePort.empty() ? "(未识别)" : dronePort.c_str(),
                        mac.empty() ? "" : ("，MAC " + mac).c_str());
        } else if (cmd == "open") {
            if (a1.empty()) {
                std::printf("用法：open COM7 [115200]\n");
                continue;
            }
            long baud = 115200;
            if (!a2.empty() && !parseUInt(a2, &baud)) {
                std::printf("波特率无效：%s\n", a2.c_str());
                continue;
            }
            std::string err;
            if (!app.serial.open(a1, (int)baud, &err)) {
                std::printf("打开 %s 失败：%s\n", a1.c_str(), err.c_str());
                continue;
            }
            app.useSerial = true;
            rebuildLink(app);
            std::printf("已切到串口 %s @ %ld，等待 ESP32-S3 桥接板上报\n", a1.c_str(), baud);
        } else if (cmd == "close") {
            if (app.link) app.link->stop();
            app.serial.close();
            app.useSerial = false;
            rebuildLink(app);
            std::printf("串口已关闭，切回内置模拟链路\n");
        } else if (cmd == "sim") {
            if (a1 == "on") {
                if (!app.sim) app.sim = std::make_unique<el::DroneSim>(app.droneCodec, &app.droneLoop);
                app.sim->start();
                std::printf("模拟无人机已启动（环回链路，回复 PING/状态/版本/解锁/电机/参数）\n");
            } else if (a1 == "off") {
                if (app.sim) app.sim->stop();
                std::printf("模拟无人机已停止\n");
            } else if (a1 == "loss") {
                if (!app.sim) {
                    std::printf("先执行 sim on\n");
                    continue;
                }
                long v = 0;
                if (!parseUInt(a2, &v)) {
                    std::printf("用法：sim loss <0-100>\n");
                    continue;
                }
                app.sim->setDropRate((double)v);
                std::printf("模拟回执丢失：%ld%%\n", v);
            } else if (a1 == "delay") {
                if (!app.sim) {
                    std::printf("先执行 sim on\n");
                    continue;
                }
                long v = 0;
                if (!parseUInt(a2, &v)) {
                    std::printf("用法：sim delay <ms>\n");
                    continue;
                }
                app.sim->setReplyDelayMs((int)v);
                std::printf("模拟回执延迟：%ld ms\n", v);
            } else {
                std::printf("用法：sim on|off|loss <pct>|delay <ms>\n");
            }
        } else if (cmd == "dev") {
            std::string hex;
            for (char c : a1) {
                if (c != ' ') hex.push_back(c);
            }
            char* end = nullptr;
            const unsigned long v = std::strtoul(hex.c_str(), &end, 16);
            if (hex.empty() || end == hex.c_str() || v > 0xFFFFFFul) {
                std::printf("用法：dev <3 或 6 位十六进制，如 4008A1>\n");
                continue;
            }
            el::DeviceIdentity id;
            id.deviceId = (uint32_t)v;
            std::strncpy(id.protocol, app.pcCodec.identity().protocol, el::kLenProtocol);
            app.pcCodec.setIdentity(id);
            app.droneCodec.setIdentity(id);
            std::printf("设备 ID 已设为 0x%06lX（两端同步）\n", v);
        } else if (cmd == "proto") {
            if (a1.empty() || a1.size() > el::kLenProtocol) {
                std::printf("用法：proto <最多 10 位 ASCII>\n");
                continue;
            }
            el::DeviceIdentity id;
            id.deviceId = app.pcCodec.identity().deviceId;
            std::strncpy(id.protocol, a1.c_str(), el::kLenProtocol);
            app.pcCodec.setIdentity(id);
            app.droneCodec.setIdentity(id);
            std::printf("协议 ID 已设为 \"%s\"\n", a1.c_str());
        } else if (cmd == "key") {
            // 与固件 espnow_link.cpp 的 setPairKey 完全同一套规则：
            // 8..16 个可打印 ASCII（无空格），两端都按 16 字节定长存放（短了右补 0）。
            bool printable = a1.size() >= 8 && a1.size() <= 16;
            for (char c : a1) {
                if (c < 0x21 || c > 0x7E) {
                    printable = false;
                    break;
                }
            }
            if (!printable) {
                std::printf("用法：key <8~16 个可打印字符，不含空格>\n");
                std::printf("例：  key CF-Drone-EL-2026    （默认值，16 字节）\n");
                std::printf("说明：无人机端只认 ASCII 口令（固件要把它写进 NVS 并显示指纹）；两端必须一致。\n");
                continue;
            }
            app.pcCodec.setKey(reinterpret_cast<const uint8_t*>(a1.data()), a1.size());
            app.droneCodec.setKey(reinterpret_cast<const uint8_t*>(a1.data()), a1.size());
            std::printf("共享密钥已更新（本机两端同步）：%u 字节，按 16 字节定长存放\n",
                        (unsigned)a1.size());
            std::printf("注意：无人机端密钥不会自动跟着改；先用 USB 连主控执行 key <同一口令>，"
                        "或用窗口向导的主控串口自动同步。\n");
        } else if (cmd == "attempts") {
            long v = 0;
            if (!parseUInt(a1, &v) || v < 1 || v > 3) {
                std::printf("用法：attempts <1-3>（草稿要求 3）\n");
                continue;
            }
            app.attempts = (int)v;
            std::printf("重发次数：%d\n", app.attempts);
        } else if (cmd == "timeout") {
            long v = 0;
            if (!parseUInt(a1, &v) || v < 20 || v > 5000) {
                std::printf("用法：timeout <20-5000 ms>\n");
                continue;
            }
            app.timeoutMs = (int)v;
            std::printf("等待回执超时：%d ms\n", app.timeoutMs);
        } else if (cmd == "monitor") {
            if (a1 == "on") {
                app.monitor = true;
            } else if (a1 == "off") {
                app.monitor = false;
            } else {
                std::printf("用法：monitor on|off\n");
                continue;
            }
            rebuildLink(app);
            std::printf("帧监视：%s\n", app.monitor ? "开" : "关");
        } else if (cmd == "stats") {
            const el::Link::Stats stats = app.link->stats();
            std::printf("发送 %llu  收到 %llu  重发 %llu  超时 %llu  坏帧 %llu  丢弃字节 %llu  主动帧 %llu\n",
                        (unsigned long long)stats.tx, (unsigned long long)stats.rx,
                        (unsigned long long)stats.retries, (unsigned long long)stats.timeouts,
                        (unsigned long long)stats.badFrames, (unsigned long long)stats.droppedBytes,
                        (unsigned long long)stats.unsolicited);
            if (app.sim) {
                const el::DroneSim::Stats simStats = app.sim->stats();
                std::printf("模拟端：请求 %llu  回执 %llu  重复 %llu  丢失 %llu  坏帧 %llu  不支持 %llu\n",
                            (unsigned long long)simStats.requests, (unsigned long long)simStats.replies,
                            (unsigned long long)simStats.duplicates, (unsigned long long)simStats.dropped,
                            (unsigned long long)simStats.badFrames, (unsigned long long)simStats.unsupported);
            }
        } else if (cmd == "ids") {
            std::printf("请求 ID 池：%s\n", app.link->idPool().describe().c_str());
        } else if (cmd == "ping") {
            sendSimple(app, el::kReqPing);
        } else if (cmd == "status") {
            sendSimple(app, el::kReqGetStatus);
        } else if (cmd == "ver") {
            sendSimple(app, el::kReqGetVersion);
        } else if (cmd == "arm") {
            sendSimple(app, el::kReqArm);
        } else if (cmd == "disarm") {
            sendSimple(app, el::kReqDisarm);
        } else if (cmd == "motor") {
            long motor = 0, throttle = 0, ms = 0;
            if (!parseUInt(a1, &motor) || !parseUInt(a2, &throttle) || !parseUInt(a3, &ms) ||
                motor < 0 || motor > 3 || throttle < 0 || throttle > 1000 || ms < 0 || ms > 10000) {
                std::printf("用法：motor <0-3> <0-1000> <ms>\n");
                continue;
            }
            std::vector<uint8_t> body;
            body.push_back((uint8_t)motor);
            appendBE16(&body, (uint16_t)throttle);
            appendBE16(&body, (uint16_t)ms);
            sendSimple(app, el::kReqMotorTest, body);
        } else if (cmd == "param") {
            if (a1.empty()) {
                std::printf("用法：param <名字>\n");
                continue;
            }
            sendSimple(app, el::kReqGetParam, bodyFromText(a1));
        } else if (cmd == "setparam") {
            if (a1.empty() || a2.empty()) {
                std::printf("用法：setparam <名字> <值>\n");
                continue;
            }
            sendSimple(app, el::kReqSetParam, bodyFromText(a1 + "=" + a2));
        } else if (cmd == "telem") {
            const el::Link::Reply reply = app.link->request(el::kReqGetTelemetry, {}, app.attempts, app.timeoutMs);
            el::Telemetry tele;
            if (reply.ok && el::decodeTelemetry(reply.body.data(), reply.body.size(), &tele)) {
                printTelemetry(tele);
                if (g_log != nullptr) g_log->telemetry(telemetryLogLine(tele));
            } else {
                std::printf("取遥测失败：%s\n", reply.error.empty() ? "回执内容不是遥测快照" : reply.error.c_str());
            }
        } else if (cmd == "watch") {
            long seconds = 5;
            if (!a1.empty() && (!parseUInt(a1, &seconds) || seconds < 1 || seconds > 600)) {
                std::printf("用法：watch [秒数 1-600]\n");
                continue;
            }
            std::printf("连续采样 %ld 秒（5Hz），Ctrl+C 可中断\n", seconds);
            std::size_t okCount = 0;
            for (long i = 0; i < seconds * 5; ++i) {
                const el::Link::Reply reply =
                    app.link->request(el::kReqGetTelemetry, {}, app.attempts, app.timeoutMs);
                el::Telemetry tele;
                if (reply.ok && el::decodeTelemetry(reply.body.data(), reply.body.size(), &tele)) {
                    ++okCount;
                    std::printf("[%5.1fs] %s\n", (double)i * 0.2, el::summarizeTelemetry(tele).c_str());
                    if (g_log != nullptr && (i % 5) == 0) g_log->telemetry(telemetryLogLine(tele));
                } else {
                    std::printf("[%5.1fs] 失败：%s\n", (double)i * 0.2,
                                reply.error.empty() ? "内容不是遥测快照" : reply.error.c_str());
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
            std::printf("采样结束：%zu/%ld 次成功\n", okCount, seconds * 5);
        } else if (cmd == "cli") {
            // 远程执行无人机 CLI：命令原样发过去，输出逐字节打回来（长输出走 0x41 分片）
            std::size_t pos = line.find_first_not_of(" \t");
            std::string command;
            if (pos != std::string::npos) {
                pos = line.find_first_of(" \t", pos);
                if (pos != std::string::npos) command = line.substr(pos + 1);
            }
            while (!command.empty() && (command.back() == ' ' || command.back() == '\t' ||
                                        command.back() == '\r')) {
                command.pop_back();
            }
            if (command.empty()) {
                std::printf("用法：cli <无人机 CLI 命令>\n");
                std::printf("例：  cli st\n      cli imu raw\n      cli arm\n");
                continue;
            }
            if (command.size() > 120) {
                std::printf("命令太长（%zu 字节），无人机端上限 120 字节\n", command.size());
                continue;
            }
            {
                std::lock_guard<std::mutex> lock(g_chunkMutex);
                g_chunkStore.clear();
            }
            std::vector<uint8_t> body(command.begin(), command.end());
            const el::Link::Reply reply =
                app.link->request(el::kReqCliExec, body, app.attempts, app.timeoutMs);
            if (!reply.ok) {
                std::printf("执行失败：%s\n", reply.error.empty() ? "没有回执" : reply.error.c_str());
                continue;
            }
            if (reply.body.empty()) {
                std::printf("（无输出）\n");
                continue;
            }
            if (reply.body[0] == el::kCliText) {
                std::printf("%s", std::string(reply.body.begin() + 1, reply.body.end()).c_str());
                if (reply.body.back() != '\n') std::printf("\n");
                continue;
            }
            // 长输出：回执里是片数，等分片到齐再按序拼
            uint16_t frames = 0;
            if (reply.body.size() >= 3) frames = (uint16_t)((reply.body[1] << 8) | reply.body[2]);
            if (frames == 0) {
                std::printf("（输出长度标记异常）\n");
                continue;
            }
            std::string all;
            for (int i = 0; i < 40; ++i) {  // 最多等 2 秒
                {
                    std::lock_guard<std::mutex> lock(g_chunkMutex);
                    if (g_chunkStore.size() >= frames) {
                        bool complete = true;
                        for (uint16_t k = 0; k < frames; ++k) {
                            if (g_chunkStore.find(k) == g_chunkStore.end()) {
                                complete = false;
                                break;
                            }
                        }
                        if (complete) {
                            for (uint16_t k = 0; k < frames; ++k) all += g_chunkStore[k];
                            break;
                        }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            if (all.empty()) {
                std::printf("分片没收齐（%u 片），再试一次或看 monitor\n", (unsigned)frames);
                continue;
            }
            std::printf("%s", all.c_str());
            if (all.back() != '\n') std::printf("\n");
        } else if (cmd == "params") {
            ParamPage page;
            std::vector<std::pair<uint16_t, float>> all;
            uint16_t start = 0;
            for (int guard = 0; guard < 8; ++guard) {
                std::vector<uint8_t> body;
                appendBE16(&body, start);
                appendBE16(&body, (uint16_t)el::kMaxParamsPerFrame);  // 4 字节 = 分页请求
                const el::Link::Reply reply =
                    app.link->request(el::kReqGetParam, body, app.attempts, app.timeoutMs);
                if (!reply.ok || !parseParamPage(reply.body, &page)) {
                    std::printf("读参数失败：%s\n", reply.error.empty() ? "回执格式不对" : reply.error.c_str());
                    all.clear();
                    break;
                }
                all.insert(all.end(), page.items.begin(), page.items.end());
                if (page.count == 0 || start + page.count >= el::paramCount()) break;
                start = (uint16_t)(start + page.count);
            }
            if (all.empty()) continue;
            std::printf("  %-6s %-18s %-14s %s\n", "ID", "名称", "中文", "当前值（默认）");
            for (const auto& item : all) {
                const el::ParamInfo* info = el::findParamById(item.first);
                if (info == nullptr) {
                    std::printf("  0x%04X  未知参数        %g\n", (unsigned)item.first, (double)item.second);
                    continue;
                }
                std::printf("  0x%04X %-18s %-14s %s（默认 %s）\n", (unsigned)info->id, info->name, info->label,
                            el::formatParamValue(*info, item.second).c_str(),
                            el::formatParamValue(*info, info->defaultValue).c_str());
            }
        } else if (cmd == "get") {
            const el::ParamInfo* info = el::findParamByName(a1);
            if (info == nullptr) {
                std::printf("没有这个参数：%s（输入 params 看全部）\n", a1.c_str());
                continue;
            }
            std::vector<uint8_t> body;
            appendBE16(&body, info->id);
            const el::Link::Reply reply = app.link->request(el::kReqGetParam, body, app.attempts, app.timeoutMs);
            ParamPage page;
            if (!reply.ok || !parseParamPage(reply.body, &page)) {
                std::printf("读取失败：%s\n", reply.error.empty() ? "回执格式不对" : reply.error.c_str());
                continue;
            }
            for (const auto& item : page.items) {
                if (item.first != info->id) continue;
                std::printf("%s（%s）= %s\n", info->label, info->name,
                            el::formatParamValue(*info, item.second).c_str());
                break;
            }
        } else if (cmd == "set") {
            const el::ParamInfo* info = el::findParamByName(a1);
            if (info == nullptr) {
                std::printf("没有这个参数：%s（输入 params 看全部）\n", a1.c_str());
                continue;
            }
            if (a2.empty()) {
                std::printf("用法：set %s <值>（范围 %s ~ %s）\n", info->name,
                            el::formatParamValue(*info, info->minValue).c_str(),
                            el::formatParamValue(*info, info->maxValue).c_str());
                continue;
            }
            const double value = std::atof(a2.c_str());
            if (!el::paramValueInRange(*info, (float)value)) {
                std::printf("值超范围：%s 允许 %s ~ %s\n", info->name,
                            el::formatParamValue(*info, info->minValue).c_str(),
                            el::formatParamValue(*info, info->maxValue).c_str());
                continue;
            }
            std::vector<uint8_t> body;
            appendBE16(&body, info->id);
            appendF32LE(&body, (float)value);
            const el::Link::Reply reply = app.link->request(el::kReqSetParam, body, app.attempts, app.timeoutMs);
            if (!reply.ok) {
                std::printf("写入失败：%s\n", reply.error.empty() ? "被拒绝" : reply.error.c_str());
                continue;
            }
            std::printf("已写入 %s（%s）= %s\n", info->label, info->name,
                        el::formatParamValue(*info, (float)value).c_str());
            std::printf("提示：参数要 save 到 NVS 才会掉电保持（CLI 命令 save）\n");
        } else if (cmd == "pair") {
            if (a1 == "status") {
                const el::Link::Reply reply =
                    app.link->request(el::kReqPairStatus, {}, app.attempts, app.timeoutMs);
                if (!reply.ok || reply.body.size() < 2) {
                    std::printf("查询配对状态失败：%s\n", reply.error.empty() ? "回执格式不对" : reply.error.c_str());
                    continue;
                }
                std::printf("配对状态：%s   密钥：%s\n", reply.body[0] != 0 ? "已配对" : "未配对",
                            reply.body[1] != 0 ? "已具备" : "缺失");
            } else if (a1 == "start") {
                const el::Link::Reply reply = app.link->request(el::kReqPairStart, {}, app.attempts, app.timeoutMs);
                if (!reply.ok) {
                    std::printf("配对失败：%s\n", reply.error.empty() ? "无人机拒绝" : reply.error.c_str());
                    continue;
                }
                std::string challenge = toHex(reply.body, 64);
                std::printf("已取得挑战：%s\n", challenge.c_str());
                std::printf("确认请执行：pair confirm\n");
                if (g_log != nullptr) g_log->line("配对", "挑战 " + challenge);
                app.pairChallenge = reply.body;
            } else if (a1 == "confirm") {
                if (app.pairChallenge.size() < 8) {
                    std::printf("还没有挑战：先执行 pair start\n");
                    continue;
                }
                // 挑战应答：8 字节挑战 + HMAC-MD5(密钥, 挑战) 的前 8 字节
                // 固件侧会核对「挑战是不是自己刚发的」并重算 HMAC，所以两端密钥必须一致
                std::vector<uint8_t> body(app.pairChallenge.begin(),
                                          app.pairChallenge.begin() + 8);
                const el::Digest proof = app.pcCodec.hmac(app.pairChallenge.data(), 8);
                body.insert(body.end(), proof.begin(), proof.begin() + 8);
                const el::Link::Reply reply =
                    app.link->request(el::kReqPairConfirm, body, app.attempts, app.timeoutMs);
                std::printf("%s\n", reply.ok ? "配对成功（两端已记录对方）"
                                             : ("配对失败：" + reply.error).c_str());
                if (g_log != nullptr) g_log->line("配对", reply.ok ? "成功" : "失败");
                if (reply.ok) app.pairChallenge.clear();
            } else {
                std::printf("用法：pair start|confirm|status（只有串口 CLI 能配对，上位机窗口里不提供）\n");
            }
        } else if (cmd == "send") {
            uint8_t typeCode = 0;
            if (a1.empty() || !parseU8(a1, &typeCode)) {
                std::printf("用法：send <类型码十六进制> [内容十六进制]\n");
                continue;
            }
            std::vector<uint8_t> body;
            if (!a2.empty()) {
                std::string hexText;
                for (char c : a2) {
                    if (c != ' ') hexText.push_back(c);
                }
                std::vector<uint8_t> raw(hexText.size() / 2 + 1);
                if (!el::fromHex(hexText, raw.data(), raw.size(), nullptr)) {
                    std::printf("内容不是合法十六进制：%s\n", a2.c_str());
                    continue;
                }
                raw.resize(hexText.size() / 2);
                body = raw;
            }
            sendSimple(app, typeCode, body);
        } else if (cmd == "log") {
            if (a1 == "on") {
                app.log.setEnabled(true);
                std::printf("会话日志：开（%s）\n", app.log.path().c_str());
            } else if (a1 == "off") {
                app.log.setEnabled(false);
                std::printf("会话日志：关\n");
            } else if (a1.empty() || a1 == "path") {
                std::printf("会话日志：%s\n遥测日志：%s\n",
                            app.log.isOpen() ? app.log.path().c_str() : "(未打开)",
                            app.log.telemetryPath().empty() ? "(未打开)" : app.log.telemetryPath().c_str());
            } else {
                std::printf("用法：log on|off|path\n");
            }
        } else if (cmd == "selftest") {
            std::string report;
            const int failed = el::runSelfTests(&report);
            std::printf("%s", report.c_str());
            std::printf("自检结束：%d 项失败\n", failed);
        } else {
            std::printf("未知命令：%s（输入 help 看命令）\n", cmd.c_str());
        }
    }

    if (app.link) app.link->stop();
    if (app.sim) app.sim->stop();
    app.serial.close();
    if (g_log != nullptr) {
        g_log->line("会话", "正常退出");
        g_log = nullptr;
        app.log.close();
    }
    std::printf("再见\n");
    return 0;
}
