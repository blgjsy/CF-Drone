// MD5 / HMAC-MD5：自带实现，不依赖 OpenSSL，便于 PC 端与 ESP32 端共用同一套算法。
// RFC 1321（MD5）+ RFC 2104（HMAC）。
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace el {

using Digest = std::array<uint8_t, 16>;

Digest md5(const void* data, std::size_t len);
Digest hmacMd5(const void* key, std::size_t keyLen, const void* data, std::size_t len);

// 大写十六进制（每字节两位），协议里的「本请求检验 / 验证信息」就是这个格式。
std::string toHexUpper(const uint8_t* data, std::size_t len);
// 解析十六进制字符串（忽略空格与 "-"），失败返回 false。
bool fromHex(const std::string& text, uint8_t* out, std::size_t cap, std::size_t* outLen);

}  // namespace el
