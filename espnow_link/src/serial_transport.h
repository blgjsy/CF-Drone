// Windows 串口（Win32 API，不依赖任何第三方库）
#pragma once

#include <string>

#include "transport.h"

namespace el {

class SerialTransport : public Transport {
public:
    SerialTransport() = default;
    ~SerialTransport() override;

    // 列出现有串口名（如 ["COM3","COM6"]）
    static std::string listPorts();

    bool open(const std::string& port, int baudRate, std::string* error);
    bool write(const uint8_t* data, std::size_t len) override;
    int read(uint8_t* data, std::size_t cap, int timeoutMs) override;
    void close() override;
    const char* name() const override { return name_.c_str(); }
    bool isOpen() const override { return handle_ != nullptr; }

private:
    void* handle_ = nullptr;  // HANDLE，避免在头文件里包含 windows.h
    std::string name_;
};

}  // namespace el
