// 上位机门面：把「链路 + 模拟器 + 结构化请求」收成一个类，
// 命令行界面（main.cpp）和窗口界面（gui_main.cpp）共用同一套逻辑。
#pragma once

#include <memory>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "link.h"
#include "loopback_transport.h"
#include "params.h"
#include "protocol.h"
#include "serial_transport.h"
#include "telemetry.h"
#include "transport.h"

namespace el {

class DroneSim;
class Logger;

class Station {
public:
    Station();
    ~Station();

    Station(const Station&) = delete;
    Station& operator=(const Station&) = delete;

    // ---- 链路 -------------------------------------------------------------
    bool startSim(std::string* err);                                  // 内置模拟无人机
    bool openSerial(const std::string& port, int baud, std::string* err);
    void closeLink();                                                 // 关链路并回到模拟
    bool simulated() const { return useSim_; }
    bool connected() const { return connected_; }   // 真串口或模拟器在跑（否则别发请求，会白等超时）
    std::string linkName() const;
    Link::Stats stats() const;

    // 收到「非本次等待」的帧时回调（主动上报、别人的回执）
    void setFrameHandler(Link::FrameHandler handler);

    // ---- 结构化请求 -------------------------------------------------------
    Link::Reply request(uint8_t typeCode, const std::vector<uint8_t>& body = std::vector<uint8_t>());

    bool fetchTelemetry(Telemetry* out, std::string* err);
    bool fetchParams(std::vector<std::pair<uint16_t, float>>* out, std::string* err);
    bool writeParam(uint16_t id, float value, std::string* err);
    bool saveParams(std::string* err);                                // 写 NVS

    // ---- 远程 CLI（0x40）--------------------------------------------------
    // 命令原文 → 无人机串口 CLI 的原始输出（逐字节一致）。
    // 一帧装得下的直接取回；装不下的由无人机随后推 0x41 分片，这里收齐再返回。
    bool cliExec(const std::string& command, std::string* out, std::string* err);

    // ---- 主控直连（USB 串口）---------------------------------------------
    // 无人机主控插 USB 时，CLI 可以直接走这条线，比 ESP-NOW 稳、也没有配对/密钥的门槛。
    // 命令行页按「本地优先」策略用它：在线就走本地，掉线再回落 ESP-NOW。
    bool openDroneSerial(const std::string& port, int baud, std::string* err);
    void closeDroneSerial();
    bool droneSerialOpen() const { return droneSerial_.isOpen(); }
    // 端口还在不在（USB 串口被拔掉后 Windows 会把它从列表里删掉）
    bool dronePortPresent() const;
    std::string droneSerialName() const;
    // 往主控串口敲一条命令，读回原始输出（到静默为止；大约 150~800 ms）
    bool cliLocal(const std::string& command, std::string* out, std::string* err);

    // ---- 配置 -------------------------------------------------------------
    void setAttempts(int attempts);
    void setTimeoutMs(int ms);
    int attempts() const { return attempts_; }
    int timeoutMs() const { return timeoutMs_; }

    Codec& codec() { return codec_; }
    void setCodecIdentity(uint32_t deviceId, const std::string& protocolId);
    uint32_t deviceId() const { return codec_.identity().deviceId; }
    std::string protocolId() const { return std::string(codec_.identity().protocol); }

    static std::string listPorts();

private:
    bool rebuildLink(Transport* transport, std::string* err);

    Codec codec_;
    Codec simCodec_;
    LoopbackTransport pcLoop_;
    LoopbackTransport droneLoop_;
    SerialTransport serial_;
    SerialTransport droneSerial_;   // 主控 USB 直连（与 ESP-NOW 链路并存）
    std::mutex droneMutex_;
    std::unique_ptr<Link> link_;
    std::unique_ptr<DroneSim> sim_;
    bool useSim_ = true;
    bool connected_ = false;
    int attempts_ = 3;
    int timeoutMs_ = 300;
    int baud_ = 115200;

    // 远程 CLI 分片收集（后台帧回调写入，cliExec 读取）
    Link::FrameHandler userFrameHandler_;
    std::mutex chunkMutex_;
    std::uint16_t chunkExpected_ = 0;
    // 分片可能比回执先到（固件发完回执立刻推分片），所以按序号先存，收齐再拼
    std::map<std::uint16_t, std::string> chunkStore_;
};

}  // namespace el
