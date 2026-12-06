#include "loopback_transport.h"

#include <algorithm>
#include <chrono>

namespace el {

LoopbackTransport::~LoopbackTransport() { close(); }

void LoopbackTransport::pair(LoopbackTransport* a, LoopbackTransport* b) {
    if (a == nullptr || b == nullptr) return;
    std::lock_guard<std::mutex> la(a->mutex_);
    std::lock_guard<std::mutex> lb(b->mutex_);
    a->peer_ = b;
    b->peer_ = a;
    a->open_ = true;
    b->open_ = true;
}

bool LoopbackTransport::write(const uint8_t* data, std::size_t len) {
    if (data == nullptr || len == 0) return true;
    LoopbackTransport* target = nullptr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!open_ || peer_ == nullptr) return false;
        target = peer_;
    }
    {
        std::lock_guard<std::mutex> lock(target->mutex_);
        if (!target->open_) return false;
        target->inbox_.insert(target->inbox_.end(), data, data + len);
    }
    target->cv_.notify_all();
    return true;
}

int LoopbackTransport::read(uint8_t* data, std::size_t cap, int timeoutMs) {
    if (data == nullptr || cap == 0) return -1;
    std::unique_lock<std::mutex> lock(mutex_);
    if (!open_) return -1;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(
                                                                 timeoutMs < 0 ? 0 : timeoutMs);
    if (!cv_.wait_until(lock, deadline, [this] { return !inbox_.empty() || !open_; })) {
        return 0;  // 超时
    }
    if (!open_) return -1;
    if (inbox_.empty()) return 0;

    const std::size_t n = std::min(cap, inbox_.size());
    for (std::size_t i = 0; i < n; ++i) {
        data[i] = inbox_.front();
        inbox_.pop_front();
    }
    return (int)n;
}

void LoopbackTransport::close() {
    LoopbackTransport* target = nullptr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!open_ && peer_ == nullptr) return;
        open_ = false;
        target = peer_;
        peer_ = nullptr;
    }
    cv_.notify_all();
    if (target != nullptr) target->cv_.notify_all();
}

}  // namespace el
