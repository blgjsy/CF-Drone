#include "selftest.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <thread>
#include <vector>

#include "drone_sim.h"
#include "link.h"
#include "loopback_transport.h"
#include "md5.h"
#include "protocol.h"

namespace el {
namespace {

class Report {
public:
    explicit Report(std::string* sink) : sink_(sink) {}

    void check(bool ok, const std::string& what, const std::string& detail = std::string()) {
        ++total_;
        if (!ok) ++failed_;
        std::ostringstream os;
        os << (ok ? "  [通过] " : "  [失败] ") << what;
        if (!detail.empty()) os << "  —— " << detail;
        os << "\n";
        sink_->append(os.str());
    }

    void section(const std::string& name) { sink_->append("\n" + name + "\n"); }

    int total() const { return total_; }
    int failed() const { return failed_; }

private:
    std::string* sink_;
    int total_ = 0;
    int failed_ = 0;
};

std::string hexOf(const uint8_t* data, std::size_t len) { return toHexUpper(data, len); }

}  // namespace

int runSelfTests(std::string* report) {
    if (report == nullptr) return -1;
    report->clear();
    Report r(report);

    // ---------------------------------------------------------------- MD5
    r.section("一、MD5 / HMAC-MD5 已知答案");
    {
        const Digest d1 = md5("", 0);
        r.check(hexOf(d1.data(), 16) == "D41D8CD98F00B204E9800998ECF8427E", "md5(\"\")",
                hexOf(d1.data(), 16));
        const Digest d2 = md5("abc", 3);
        r.check(hexOf(d2.data(), 16) == "900150983CD24FB0D6963F7D28E17F72", "md5(\"abc\")",
                hexOf(d2.data(), 16));
        const char* msg = "The quick brown fox jumps over the lazy dog";
        const Digest d3 = md5(msg, std::strlen(msg));
        r.check(hexOf(d3.data(), 16) == "9E107D9D372BB6826BD81D3542A419D6", "md5(quick brown fox)",
                hexOf(d3.data(), 16));

        // RFC 2202 test case 1: key = 0x0b * 16, data = "Hi There"
        uint8_t key[16];
        std::memset(key, 0x0b, sizeof(key));
        const Digest h1 = hmacMd5(key, sizeof(key), "Hi There", 8);
        r.check(hexOf(h1.data(), 16) == "9294727A3638BB1C13F48EF8158BFC9D", "hmac-md5 RFC2202 #1",
                hexOf(h1.data(), 16));

        // RFC 2202 test case 2: key = "Jefe", data = "what do ya want for nothing?"
        const Digest h2 = hmacMd5("Jefe", 4, "what do ya want for nothing?", 28);
        r.check(hexOf(h2.data(), 16) == "750C783E6AB0B503EAA86E310A5DB738", "hmac-md5 RFC2202 #2",
                hexOf(h2.data(), 16));
    }

    // ---------------------------------------------------------------- 帧往返
    r.section("二、250 字节帧编解码");
    Codec codec;
    DeviceIdentity identity;
    identity.deviceId = 0x004008A1u;
    std::strncpy(identity.protocol, "0000000001", kLenProtocol);
    codec.setIdentity(identity);

    Frame out;
    out.type = PktType::Request;
    out.deviceId = 0x004008A1u;
    std::strncpy(out.protocol, "0000000001", kLenProtocol);
    out.requestId = 0x0005;
    out.typeCode = kReqPing;
    out.result = 0;
    out.body = {0xDE, 0xAD, 0xBE, 0xEF};

    uint8_t wire[kFrameSize];
    codec.encode(out, wire);
    r.check(wire[kOffType] == (uint8_t)'A', "包类型字节 = 'A'",
            std::to_string((int)wire[kOffType]));
    r.check(wire[kOffType + 1] == 0x00, "包类型第 2 字节 = 0x00");
    r.check(wire[kOffDeviceId + 1] == 0x40 && wire[kOffDeviceId + 2] == 0x08 &&
                wire[kOffDeviceId + 3] == 0xA1,
            "设备 ID 低 3 字节 = 40 08 A1");
    r.check(std::memcmp(wire + kOffProtocol, "0000000001", kLenProtocol) == 0, "协议 ID = 10 位 ASCII");
    r.check(wire[kOffRequestId] == 0x00 && wire[kOffRequestId + 1] == 0x05, "请求 ID 大端 = 0x0005");
    r.check(wire[kOffPayload] == kReqPing, "内容区首字节 = 请求类型码");
    r.check(wire[kOffPayload + 1] == 0, "内容区第 2 字节 = 结果码");
    r.check(wire[kOffPayload + 2] == 0x00 && wire[kOffPayload + 3] == 0x04, "内容长度 = 4");
    r.check(wire[kOffPayload + 4] == 0xDE && wire[kOffPayload + 7] == 0xEF, "内容本体写入正确");
    r.check(wire[kOffPayload + 8] == 0x00, "内容不足部分补 0x00");
    r.check(codec.verify(wire), "自检：校验 + 签名通过");

    {
        Frame back;
        const bool decoded = codec.decode(wire, &back);
        r.check(decoded, "解码成功");
        r.check(back.requestId == 0x0005 && back.typeCode == kReqPing, "解码字段一致");
        r.check(back.body.size() == 4 && back.body[0] == 0xDE, "解码内容长度一致");
        r.check(std::strncmp(back.protocol, "0000000001", kLenProtocol) == 0, "解码协议 ID 一致");
        r.check(back.type == PktType::Request, "解码包类型一致");
    }

    // ---------------------------------------------------------------- 篡改检测
    r.section("三、篡改检测");
    {
        uint8_t tampered[kFrameSize];
        std::memcpy(tampered, wire, kFrameSize);
        tampered[kOffDeviceId + 3] ^= 0x01;
        r.check(!codec.verify(tampered), "改设备 ID 后校验失败（预期）");

        std::memcpy(tampered, wire, kFrameSize);
        tampered[kOffPayload + 4] ^= 0x80;
        r.check(!codec.verify(tampered), "改内容后校验失败（预期）");

        std::memcpy(tampered, wire, kFrameSize);
        tampered[kOffChecksum + 3] = (tampered[kOffChecksum + 3] == '0') ? '1' : '0';
        r.check(!codec.verify(tampered), "改检验字段后签名失败（预期）");

        std::memcpy(tampered, wire, kFrameSize);
        tampered[kOffSignature + 2] = (tampered[kOffSignature + 2] == '0') ? '1' : '0';
        r.check(!codec.verify(tampered), "改签名字段后校验失败（预期）");

        Codec otherKey;
        uint8_t k2[16];
        std::memset(k2, 0x33, sizeof(k2));
        otherKey.setKey(k2, sizeof(k2));
        r.check(!otherKey.verify(wire), "换密钥后验签失败（预期）");

        std::memcpy(tampered, wire, kFrameSize);
        tampered[kOffType] = 'C';
        r.check(!codec.verify(tampered), "非法包类型被拒绝");
    }

    // ---------------------------------------------------------------- 内容长度边界
    r.section("四、内容长度边界");
    {
        Frame big;
        big.requestId = 1;
        big.typeCode = kReqSetParam;
        big.body.assign(kMaxBody + 50, 0x5A);
        uint8_t buf[kFrameSize];
        codec.encode(big, buf);
        Frame back;
        r.check(codec.decode(buf, &back), "超长内容仍可解码");
        r.check(back.body.size() == kMaxBody, "超长内容被截到 200 字节",
                std::to_string(back.body.size()));

        Frame empty;
        empty.requestId = 2;
        empty.typeCode = kReqGetStatus;
        codec.encode(empty, buf);
        Frame back2;
        r.check(codec.decode(buf, &back2), "空内容可解码");
        r.check(back2.body.empty(), "空内容长度为 0");
    }

    // ---------------------------------------------------------------- 请求 ID 池
    r.section("五、请求 ID 池（0..F，记最近 10 条）");
    {
        RequestIdPool pool;
        std::vector<uint16_t> used;
        bool allDistinct = true;
        for (int i = 0; i < 16; ++i) {
            const uint16_t id = pool.alloc();
            for (uint16_t prev : used) {
                if (prev == id) allDistinct = false;
            }
            used.push_back(id);
        }
        r.check(allDistinct, "连续 16 次分配的 ID 互不重复");
        bool inRange = true;
        for (uint16_t id : used) {
            if (id >= 16) inRange = false;
        }
        r.check(inRange, "ID 都在 0x0..0xF 范围内");

        RequestIdPool pool2;
        for (int i = 0; i < 10; ++i) {
            const uint16_t id = pool2.alloc();
            pool2.release(id);
        }
        // 最近 10 条被占满，下一次分配必须是 0..15 中没出现过的那 6 个之一
        const uint16_t next = pool2.alloc();
        r.check(!pool2.isRecent(next), "新分配的 ID 不在最近 10 条内",
                "next=" + std::to_string(next));
    }

    // ---------------------------------------------------------------- 回执缓存
    r.section("六、回执缓存（重复请求返回同一回执）");
    {
        ReplyCache cache;
        uint8_t frame[kFrameSize];
        for (int i = 0; i < 12; ++i) {
            std::memset(frame, i, kFrameSize);
            cache.put((uint16_t)i, frame);
        }
        r.check(cache.size() == ReplyCache::kMax, "缓存只保留最近 10 条",
                std::to_string(cache.size()));
        uint8_t got[kFrameSize];
        r.check(!cache.get(0, got), "最老的 ID 已被淘汰（预期取不到）");
        r.check(cache.get(11, got), "最新的 ID 取得到");
        r.check(got[0] == 11, "取回的内容与写入一致", std::to_string((int)got[0]));
    }

    // ---------------------------------------------------------------- 流式解帧
    r.section("七、流式解帧与重同步");
    {
        Codec c2;
        c2.setIdentity(identity);
        Frame f;
        f.requestId = 7;
        f.typeCode = kReqPing;
        uint8_t one[kFrameSize];
        c2.encode(f, one);

        FrameParser parser;
        // 前面塞垃圾，模拟上电时的半截数据
        const uint8_t junk[37] = {0};
        parser.feed(junk, sizeof(junk));
        parser.feed(one, kFrameSize);
        uint8_t got[kFrameSize];
        r.check(parser.next(c2, got), "跳过垃圾后能取出帧");
        r.check(std::memcmp(got, one, kFrameSize) == 0, "取出的帧与原始一致");

        FrameParser parser2;
        parser2.feed(one, kFrameSize);
        parser2.feed(one, kFrameSize);
        r.check(parser2.next(c2, got), "连续两帧：第一帧");
        r.check(parser2.next(c2, got), "连续两帧：第二帧");
        r.check(!parser2.next(c2, got), "没有更多帧时返回 false");

        FrameParser parser3;
        parser3.feed(one, kFrameSize / 2);
        r.check(!parser3.next(c2, got), "半截帧不会被误判为完整帧");
    }

    // ---------------------------------------------------------------- 端到端（环回 + 模拟无人机）
    r.section("八、端到端：请求 / 回执 / 重发 / 去重");
    {
        LoopbackTransport pcSide;
        LoopbackTransport droneSide;
        pcSide.setName("pc");
        droneSide.setName("drone");
        LoopbackTransport::pair(&pcSide, &droneSide);

        Codec pcCodec;
        Codec droneCodec;
        pcCodec.setIdentity(identity);
        droneCodec.setIdentity(identity);

        DroneSim sim(droneCodec, &droneSide);
        sim.start();

        Link link(pcCodec, &pcSide);
        link.start();

        // 正常一次往返
        const Link::Reply ping = link.request(kReqPing, {}, 3, 200);
        r.check(ping.ok, "PING 收到回执", ping.error);
        r.check(ping.attempts == 1, "PING 只发了 1 次", std::to_string(ping.attempts));
        r.check(ping.body.size() == 4, "PING 回执带 4 字节内容", std::to_string(ping.body.size()));

        const Link::Reply status = link.request(kReqGetStatus, {}, 3, 200);
        r.check(status.ok, "取状态收到回执", status.error);
        const std::string statusText(status.body.begin(), status.body.end());
        r.check(statusText.find("armed=") != std::string::npos, "状态内容可读", statusText);

        // 人为把同一帧发两遍：第二轮必须命中回执缓存（stats.duplicates +1）
        Frame dup;
        dup.requestId = 0x000E;
        dup.typeCode = kReqArm;
        uint8_t dupWire[kFrameSize];
        pcCodec.encode(dup, dupWire);
        pcSide.write(dupWire, kFrameSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        pcSide.write(dupWire, kFrameSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
        const DroneSim::Stats simStats = sim.stats();
        r.check(simStats.duplicates >= 1, "重复请求命中回执缓存（不重复执行）",
                "duplicates=" + std::to_string(simStats.duplicates));

        // 100% 丢弃回执 → 必须发满 3 次后失败
        sim.setDropRate(100.0);
        const Link::Reply lost = link.request(kReqGetVersion, {}, 3, 80);
        r.check(!lost.ok, "回执全丢时请求失败（预期）");
        r.check(lost.attempts == 3, "失败前正好发 3 次（草稿要求）", std::to_string(lost.attempts));
        sim.setDropRate(0.0);

        // 恢复后仍能正常通信
        const Link::Reply ver = link.request(kReqGetVersion, {}, 3, 200);
        r.check(ver.ok, "恢复后取版本成功", ver.error);
        const std::string verText(ver.body.begin(), ver.body.end());
        r.check(verText.find("sim") != std::string::npos, "版本内容可读", verText);

        const Link::Stats linkStats = link.stats();
        r.check(linkStats.tx >= 5, "发送计数有累加", std::to_string(linkStats.tx));
        r.check(linkStats.retries >= 2, "重发计数有累加", std::to_string(linkStats.retries));

        link.stop();
        sim.stop();
    }

    {
        std::ostringstream os;
        os << "\n合计：" << (r.total() - r.failed()) << " / " << r.total() << " 项通过，"
           << r.failed() << " 项失败。\n";
        report->append(os.str());
    }
    return r.failed();
}

}  // namespace el
