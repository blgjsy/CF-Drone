#include "md5.h"

#include <cstring>

namespace el {
namespace {

constexpr uint32_t kInit[4] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u};

// floor(abs(sin(i + 1)) * 2^32)，MD5 规定的 64 个常量
constexpr uint32_t kT[64] = {
    0xd76aa478u, 0xe8c7b756u, 0x242070dbu, 0xc1bdceeeu, 0xf57c0fafu, 0x4787c62au,
    0xa8304613u, 0xfd469501u, 0x698098d8u, 0x8b44f7afu, 0xffff5bb1u, 0x895cd7beu,
    0x6b901122u, 0xfd987193u, 0xa679438eu, 0x49b40821u, 0xf61e2562u, 0xc040b340u,
    0x265e5a51u, 0xe9b6c7aau, 0xd62f105du, 0x02441453u, 0xd8a1e681u, 0xe7d3fbc8u,
    0x21e1cde6u, 0xc33707d6u, 0xf4d50d87u, 0x455a14edu, 0xa9e3e905u, 0xfcefa3f8u,
    0x676f02d9u, 0x8d2a4c8au, 0xfffa3942u, 0x8771f681u, 0x6d9d6122u, 0xfde5380cu,
    0xa4beea44u, 0x4bdecfa9u, 0xf6bb4b60u, 0xbebfbc70u, 0x289b7ec6u, 0xeaa127fau,
    0xd4ef3085u, 0x04881d05u, 0xd9d4d039u, 0xe6db99e5u, 0x1fa27cf8u, 0xc4ac5665u,
    0xf4292244u, 0x432aff97u, 0xab9423a7u, 0xfc93a039u, 0x655b59c3u, 0x8f0ccc92u,
    0xffeff47du, 0x85845dd1u, 0x6fa87e4fu, 0xfe2ce6e0u, 0xa3014314u, 0x4e0811a1u,
    0xf7537e82u, 0xbd3af235u, 0x2ad7d2bbu, 0xeb86d391u};

constexpr uint8_t kShift[64] = {7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
                                5, 9,  14, 20, 5, 9,  14, 20, 5, 9,  14, 20, 5, 9,  14, 20,
                                4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
                                6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21};

inline uint32_t rotl(uint32_t x, unsigned s) { return (x << s) | (x >> (32u - s)); }

inline uint32_t loadLE32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

inline void storeLE32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

struct Md5Ctx {
    uint32_t h[4];
    uint64_t totalBits;
    uint8_t block[64];
    std::size_t used;
};

void md5Init(Md5Ctx* c) {
    std::memcpy(c->h, kInit, sizeof(kInit));
    c->totalBits = 0;
    c->used = 0;
}

void md5Transform(Md5Ctx* c, const uint8_t* block) {
    uint32_t m[16];
    for (int i = 0; i < 16; ++i) m[i] = loadLE32(block + 4 * i);

    uint32_t a = c->h[0], b = c->h[1], cc = c->h[2], d = c->h[3];
    for (int i = 0; i < 64; ++i) {
        uint32_t f;
        int g;
        if (i < 16) {
            f = (b & cc) | (~b & d);
            g = i;
        } else if (i < 32) {
            f = (d & b) | (~d & cc);
            g = (5 * i + 1) & 15;
        } else if (i < 48) {
            f = b ^ cc ^ d;
            g = (3 * i + 5) & 15;
        } else {
            f = cc ^ (b | ~d);
            g = (7 * i) & 15;
        }
        const uint32_t tmp = d;
        d = cc;
        cc = b;
        b = b + rotl(a + f + kT[i] + m[g], kShift[i]);
        a = tmp;
    }
    c->h[0] += a;
    c->h[1] += b;
    c->h[2] += cc;
    c->h[3] += d;
}

void md5Update(Md5Ctx* c, const uint8_t* data, std::size_t len) {
    c->totalBits += (uint64_t)len * 8u;
    while (len > 0) {
        const std::size_t room = 64 - c->used;
        const std::size_t take = (len < room) ? len : room;
        std::memcpy(c->block + c->used, data, take);
        c->used += take;
        data += take;
        len -= take;
        if (c->used == 64) {
            md5Transform(c, c->block);
            c->used = 0;
        }
    }
}

Digest md5Final(Md5Ctx* c) {
    const uint64_t bits = c->totalBits;
    uint8_t pad[72];
    std::memset(pad, 0, sizeof(pad));
    pad[0] = 0x80;
    std::size_t padLen = (c->used < 56) ? (56 - c->used) : (120 - c->used);
    // 长度字段单独追加，故这里不把 bit 长度放进 pad
    md5Update(c, pad, padLen);
    uint8_t lenBuf[8];
    for (int i = 0; i < 8; ++i) lenBuf[i] = (uint8_t)((bits >> (8 * i)) & 0xFF);
    c->totalBits = 0;  // 追加长度不再计入
    md5Update(c, lenBuf, 8);

    Digest out{};
    for (int i = 0; i < 4; ++i) storeLE32(out.data() + 4 * i, c->h[i]);
    return out;
}

}  // namespace

Digest md5(const void* data, std::size_t len) {
    Md5Ctx c;
    md5Init(&c);
    md5Update(&c, static_cast<const uint8_t*>(data), len);
    return md5Final(&c);
}

Digest hmacMd5(const void* key, std::size_t keyLen, const void* data, std::size_t len) {
    constexpr std::size_t kBlock = 64;
    uint8_t k0[kBlock];
    std::memset(k0, 0, sizeof(k0));
    if (keyLen > kBlock) {
        const Digest hk = md5(key, keyLen);
        std::memcpy(k0, hk.data(), hk.size());
    } else if (keyLen > 0) {
        std::memcpy(k0, key, keyLen);
    }

    uint8_t ipad[kBlock];
    uint8_t opad[kBlock];
    for (std::size_t i = 0; i < kBlock; ++i) {
        ipad[i] = (uint8_t)(k0[i] ^ 0x36);
        opad[i] = (uint8_t)(k0[i] ^ 0x5C);
    }

    Md5Ctx inner;
    md5Init(&inner);
    md5Update(&inner, ipad, kBlock);
    md5Update(&inner, static_cast<const uint8_t*>(data), len);
    const Digest innerDigest = md5Final(&inner);

    Md5Ctx outer;
    md5Init(&outer);
    md5Update(&outer, opad, kBlock);
    md5Update(&outer, innerDigest.data(), innerDigest.size());
    return md5Final(&outer);
}

std::string toHexUpper(const uint8_t* data, std::size_t len) {
    static const char kHex[] = "0123456789ABCDEF";
    std::string s;
    s.resize(len * 2);
    for (std::size_t i = 0; i < len; ++i) {
        s[2 * i] = kHex[(data[i] >> 4) & 0x0F];
        s[2 * i + 1] = kHex[data[i] & 0x0F];
    }
    return s;
}

bool fromHex(const std::string& text, uint8_t* out, std::size_t cap, std::size_t* outLen) {
    std::size_t n = 0;
    int hi = -1;
    for (char ch : text) {
        int v;
        if (ch >= '0' && ch <= '9') {
            v = ch - '0';
        } else if (ch >= 'a' && ch <= 'f') {
            v = ch - 'a' + 10;
        } else if (ch >= 'A' && ch <= 'F') {
            v = ch - 'A' + 10;
        } else if (ch == ' ' || ch == '\t' || ch == '-' || ch == ':' || ch == ',') {
            continue;
        } else {
            return false;
        }
        if (hi < 0) {
            hi = v;
        } else {
            if (n >= cap) return false;
            out[n++] = (uint8_t)((hi << 4) | v);
            hi = -1;
        }
    }
    if (hi >= 0) return false;  // 奇数个半字节
    if (outLen != nullptr) *outLen = n;
    return true;
}

}  // namespace el
