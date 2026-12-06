#include "link.h"

#include <cstring>
#include <map>

namespace el {

Link::Link(Codec& codec, Transport* transport) : codec_(codec), transport_(transport) {}

Link::~Link() { stop(); }

void Link::start() {
    if (running_.exchange(true)) return;
    reader_ = std::thread(&Link::readerLoop, this);
}

void Link::stop() {
    if (!running_.exchange(false)) return;
    cv_.notify_all();
    if (reader_.joinable()) reader_.join();
}

void Link::setFrameHandler(FrameHandler handler) {
    std::lock_guard<std::mutex> lock(mutex_);
    handler_ = std::move(handler);
}

Link::Stats Link::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void Link::readerLoop() {
    uint8_t buffer[512];
    FrameParser parser;
    uint64_t lastDropped = 0;

    while (running_.load()) {
        if (transport_ == nullptr || !transport_->isOpen()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        const int n = transport_->read(buffer, sizeof(buffer), 50);
        if (n > 0) {
            parser.feed(buffer, (std::size_t)n);
        } else if (n < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

        uint8_t raw[kFrameSize];
        while (parser.next(codec_, raw)) {
            Frame frame;
            if (!codec_.decode(raw, &frame)) {
                std::lock_guard<std::mutex> lock(mutex_);
                ++stats_.badFrames;
                continue;
            }

            FrameHandler handlerCopy;
            bool consumed = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ++stats_.rx;
                const auto waitIt = waiting_.find(frame.requestId);
                if (frame.type == PktType::Reply && waitIt != waiting_.end() &&
                    frame.typeCode == waitIt->second) {
                    inbox_[frame.requestId] = frame;
                    consumed = true;
                } else {
                    ++stats_.unsolicited;
                    handlerCopy = handler_;
                }
            }
            if (consumed) {
                cv_.notify_all();
            } else if (handlerCopy) {
                handlerCopy(frame);
            }
        }

        const uint64_t dropped = parser.dropped();
        if (dropped != lastDropped) {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.droppedBytes += (dropped - lastDropped);
            lastDropped = dropped;
        }
    }
}

Link::Reply Link::request(uint8_t typeCode, const std::vector<uint8_t>& body, int attempts,
                          int timeoutMs) {
    Reply reply;
    reply.typeCode = typeCode;
    if (attempts < 1) attempts = 1;
    if (timeoutMs < 1) timeoutMs = 1;

    if (transport_ == nullptr || !transport_->isOpen()) {
        reply.error = "链路未打开";
        return reply;
    }

    const uint16_t requestId = ids_.alloc();
    reply.requestId = requestId;

    Frame frame;
    frame.type = PktType::Request;
    frame.deviceId = codec_.identity().deviceId;
    std::memcpy(frame.protocol, codec_.identity().protocol, sizeof(frame.protocol));
    frame.protocol[kLenProtocol] = '\0';
    frame.requestId = requestId;
    frame.typeCode = typeCode;
    frame.result = 0;
    frame.body = body;

    uint8_t wire[kFrameSize];
    codec_.encode(frame, wire);

    const auto started = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        waiting_.insert({requestId, typeCode});
        inbox_.erase(requestId);
    }

    for (int attempt = 1; attempt <= attempts; ++attempt) {
        reply.attempts = attempt;
        if (attempt > 1) {
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.retries;
        }

        if (!transport_->write(wire, kFrameSize)) {
            reply.error = "串口写入失败";
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.tx;
        }

        std::unique_lock<std::mutex> lock(mutex_);
        const bool got = cv_.wait_for(lock, std::chrono::milliseconds(timeoutMs), [this, requestId] {
            return inbox_.find(requestId) != inbox_.end();
        });
        if (got) {
            const Frame answered = inbox_[requestId];
            inbox_.erase(requestId);
            lock.unlock();
            reply.ok = true;
            reply.result = answered.result;
            reply.body = answered.body;
            reply.error.clear();
            break;
        }
        ++stats_.timeouts;
        lock.unlock();
        reply.error = "等待回执超时";
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        waiting_.erase(requestId);
        inbox_.erase(requestId);
        if (reply.ok) {
            // 成功：保留在最近 10 条里
        }
    }
    ids_.release(requestId);

    const auto finished = std::chrono::steady_clock::now();
    reply.elapsedMs =
        std::chrono::duration<double, std::milli>(finished - started).count();
    return reply;
}

}  // namespace el
