// 内置自检：编解码、校验、签名、ID 池、去重、重发全都在没有硬件的情况下跑一遍。
#pragma once

#include <string>

namespace el {

// 返回失败项数量（0 = 全过），report 里是逐项结果
int runSelfTests(std::string* report);

}  // namespace el
