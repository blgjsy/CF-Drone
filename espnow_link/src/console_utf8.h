// 控制台/字符串编码统一（Windows）
//
// 背景：源码是 UTF-8，narrow 字符串字面量在 GCC/MinGW 与 MSVC(/utf-8) 下都保持
// UTF-8 字节；但中文 Windows 的控制台默认代码页是 936(GBK)，直接把 UTF-8 字节写
// 进去就会显示成「涓婁綅鏈?」这类乱码。这里在启动时把控制台输入/输出代码页切到
// 65001(UTF-8)，退出时恢复，做到「源码 UTF-8 → 控制台 UTF-8」全链路一致。
//
// 另外 Windows 的 A 版 API（FormatMessageA 等）返回的是 ANSI(GBK) 文本，混进
// UTF-8 输出里同样会乱码，用 ansiToUtf8()/wideToUtf8() 统一转换。
#pragma once

#include <string>

namespace el {

// 控制台代码页的实际情况，供 `--diag` 打印诊断信息
struct ConsoleEncodingInfo {
    bool hasConsole = false;  // 进程是否挂着控制台（GetConsoleWindow() != NULL）
    unsigned before = 0;      // 切换前的输出代码页（无控制台时为 0）
    unsigned after = 0;       // 切换后的输出代码页（无控制台时为 0）
};

// 让控制台按 UTF-8 收发中文：只要有控制台就切（即使 stdout 被重定向到文件，
// 因为错误信息走 stderr 时同样需要一个 UTF-8 控制台）。重定向的文件本身仍是
// 标准 UTF-8 字节，不受影响。退出时自动恢复原代码页（atexit）。
void initConsoleUtf8();

// 读回 initConsoleUtf8() 之后的代码页信息。
ConsoleEncodingInfo consoleEncodingInfo();

// Win32 ANSI 文本（中文系统为 GBK）→ UTF-8；非 Windows 平台原样返回。
std::string ansiToUtf8(const char* text);

// UTF-16 文本 → UTF-8；非 Windows 平台做尽力而为的截断转换。
std::string wideToUtf8(const wchar_t* text);

}  // namespace el
