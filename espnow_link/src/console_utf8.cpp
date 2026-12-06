#include "console_utf8.h"

#if defined(_WIN32)
#include <windows.h>

#include <cstdlib>
#endif

namespace el {

#if defined(_WIN32)

namespace {

struct ConsoleState {
    UINT savedOutputCp = 0;
    UINT savedInputCp = 0;
    UINT currentOutputCp = 0;
    bool hasConsole = false;
    bool changed = false;
};

ConsoleState g_console;

void restoreConsole() {
    if (!g_console.changed) return;
    ::SetConsoleOutputCP(g_console.savedOutputCp);
    ::SetConsoleCP(g_console.savedInputCp);
    g_console.changed = false;
}

}  // namespace

std::string wideToUtf8(const wchar_t* text) {
    if (text == nullptr || text[0] == L'\0') return std::string();
    const int need = ::WideCharToMultiByte(CP_UTF8, 0, text, -1, nullptr, 0, nullptr, nullptr);
    if (need <= 1) return std::string();
    std::string out((std::size_t)need, '\0');
    const int got = ::WideCharToMultiByte(CP_UTF8, 0, text, -1, out.data(), need, nullptr, nullptr);
    if (got <= 1) return std::string();
    out.resize((std::size_t)got - 1);  // 去掉结尾写进去的 '\0'
    return out;
}

std::string ansiToUtf8(const char* text) {
    if (text == nullptr || text[0] == '\0') return std::string();
    const int wlen = ::MultiByteToWideChar(CP_ACP, 0, text, -1, nullptr, 0);
    if (wlen <= 1) return std::string(text);  // 不是合法 ANSI，原样返回
    std::wstring wide((std::size_t)wlen, L'\0');
    if (::MultiByteToWideChar(CP_ACP, 0, text, -1, wide.data(), wlen) <= 0) {
        return std::string(text);
    }
    wide.resize((std::size_t)wlen - 1);
    return wideToUtf8(wide.c_str());
}

ConsoleEncodingInfo consoleEncodingInfo() {
    ConsoleEncodingInfo info;
    info.hasConsole = g_console.hasConsole;
    info.before = g_console.savedOutputCp;
    info.after = g_console.currentOutputCp;
    return info;
}

void initConsoleUtf8() {
    // 判断依据是「本进程有没有控制台」，而不是「stdout 是不是控制台」：
    // `prog > out.txt` 时 stdout 是文件，但 stderr/提示仍可能写控制台。
    if (::GetConsoleWindow() == nullptr) return;  // 完全无控制台（如服务/管道里跑）

    g_console.hasConsole = true;
    g_console.savedOutputCp = ::GetConsoleOutputCP();
    g_console.savedInputCp = ::GetConsoleCP();
    g_console.currentOutputCp = g_console.savedOutputCp;

    if (g_console.savedOutputCp != CP_UTF8) {
        ::SetConsoleOutputCP(CP_UTF8);
        g_console.currentOutputCp = ::GetConsoleOutputCP();  // 读回，别假设成功
        g_console.changed = true;
    }
    if (g_console.savedInputCp != CP_UTF8) {
        ::SetConsoleCP(CP_UTF8);
        g_console.changed = true;
    }
    if (g_console.changed) std::atexit(&restoreConsole);
}

#else  // !_WIN32

void initConsoleUtf8() {}

ConsoleEncodingInfo consoleEncodingInfo() { return ConsoleEncodingInfo(); }

std::string wideToUtf8(const wchar_t* text) {
    if (text == nullptr) return std::string();
    std::string out;
    for (const wchar_t* p = text; *p != L'\0'; ++p) {
        out.push_back((*p < 0x80) ? (char)(*p) : '?');
    }
    return out;
}

std::string ansiToUtf8(const char* text) { return text == nullptr ? std::string() : std::string(text); }

#endif

}  // namespace el
