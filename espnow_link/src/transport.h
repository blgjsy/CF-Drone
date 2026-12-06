// 传输层抽象：串口（真实硬件）与环回（无硬件自测）共用同一套链路逻辑。
#pragma once

#include <cstddef>
#include <cstdint>

namespace el {

class Transport {
public:
    virtual ~Transport() = default;

    // 写入全部字节；失败返回 false
    virtual bool write(const uint8_t* data, std::size_t len) = 0;
    // 最多等 timeoutMs 毫秒；返回实际读到的字节数，0=超时，<0=错误/已关闭
    virtual int read(uint8_t* data, std::size_t cap, int timeoutMs) = 0;
    virtual void close() = 0;
    virtual const char* name() const = 0;
    virtual bool isOpen() const = 0;
};

}  // namespace el
