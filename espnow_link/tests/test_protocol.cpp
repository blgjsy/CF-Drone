// 协议自检入口：不需要硬件，跑一遍编解码 / 校验 / 签名 / 重发 / 去重。
// 返回码：0 = 全部通过，非 0 = 失败项数量（可直接接进 CI）。
#include <iostream>
#include <string>

#include "selftest.h"

int main() {
    std::string report;
    const int failed = el::runSelfTests(&report);
    std::cout << report;
    std::cout << (failed == 0 ? "自检通过。\n" : "自检存在失败项。\n");
    return failed == 0 ? 0 : 1;
}
