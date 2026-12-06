#include "serial_transport.h"

#include "console_utf8.h"

#ifdef _WIN32
#include <windows.h>

#include <cstdio>
#include <vector>
#endif

namespace el {

#ifdef _WIN32

namespace {

HANDLE asHandle(void* p) { return reinterpret_cast<HANDLE>(p); }

std::string lastErrorText() {
    const DWORD code = GetLastError();
    wchar_t buf[512] = {0};
    const DWORD n = FormatMessageW(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
                                   nullptr, code, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT), buf,
                                   (DWORD)(sizeof(buf) / sizeof(buf[0]) - 1), nullptr);
    // W 版返回 UTF-16，必须转成 UTF-8 再拼进输出；直接 FormatMessageA 拿到的是
    // GBK 文本，混进 UTF-8 输出就成了乱码
    std::string text = (n > 0) ? el::wideToUtf8(buf) : std::string("未知错误");
    while (!text.empty() && (text.back() == '\r' || text.back() == '\n' || text.back() == ' ')) {
        text.pop_back();
    }
    char codeText[32];
    std::snprintf(codeText, sizeof(codeText), " (Win32=%lu)", (unsigned long)code);
    return text + codeText;
}

}  // namespace

std::string SerialTransport::listPorts() {
    std::string result;
    HKEY key = nullptr;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &key) !=
        ERROR_SUCCESS) {
        return "(读取注册表失败，没有可用串口？)";
    }
    for (DWORD index = 0;; ++index) {
        char valueName[256];
        BYTE data[256];
        DWORD nameLen = sizeof(valueName);
        DWORD dataLen = sizeof(data);
        DWORD type = 0;
        const LONG rc = RegEnumValueA(key, index, valueName, &nameLen, nullptr, &type, data, &dataLen);
        if (rc == ERROR_NO_MORE_ITEMS) break;
        if (rc != ERROR_SUCCESS) break;
        if (type != REG_SZ || dataLen == 0) continue;
        const char* port = reinterpret_cast<const char*>(data);
        if (!result.empty()) result += "  ";
        result += port;
        result += "(";
        result += valueName;
        result += ")";
    }
    RegCloseKey(key);
    if (result.empty()) result = "(没有检测到串口设备)";
    return result;
}

SerialTransport::~SerialTransport() { close(); }

bool SerialTransport::open(const std::string& port, int baudRate, std::string* error) {
    close();

    // COM10 及以上必须用 \\.\ 前缀，COM1-9 用同一写法也合法
    std::string path = "\\\\.\\" + port;
    HANDLE h = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
                           FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        if (error != nullptr) *error = "打开 " + port + " 失败：" + lastErrorText();
        return false;
    }

    SetupComm(h, 8192, 8192);

    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) {
        if (error != nullptr) *error = "GetCommState 失败：" + lastErrorText();
        CloseHandle(h);
        return false;
    }
    dcb.BaudRate = (DWORD)baudRate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    if (!SetCommState(h, &dcb)) {
        if (error != nullptr) *error = "SetCommState 失败：" + lastErrorText();
        CloseHandle(h);
        return false;
    }

    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT);

    handle_ = reinterpret_cast<void*>(h);
    name_ = port;
    return true;
}

bool SerialTransport::write(const uint8_t* data, std::size_t len) {
    if (handle_ == nullptr || data == nullptr) return false;
    HANDLE h = asHandle(handle_);
    std::size_t done = 0;
    while (done < len) {
        DWORD written = 0;
        const DWORD chunk = (DWORD)((len - done) > 1024 ? 1024 : (len - done));
        if (!WriteFile(h, data + done, chunk, &written, nullptr)) return false;
        if (written == 0) return false;
        done += written;
    }
    return true;
}

int SerialTransport::read(uint8_t* data, std::size_t cap, int timeoutMs) {
    if (handle_ == nullptr || data == nullptr || cap == 0) return -1;
    HANDLE h = asHandle(handle_);

    // 有数据立刻返回；没数据最多等 timeoutMs
    COMMTIMEOUTS t{};
    t.ReadIntervalTimeout = MAXDWORD;
    t.ReadTotalTimeoutMultiplier = MAXDWORD;
    t.ReadTotalTimeoutConstant = (DWORD)(timeoutMs < 0 ? 0 : timeoutMs);
    t.WriteTotalTimeoutMultiplier = 100;
    t.WriteTotalTimeoutConstant = 200;
    if (!SetCommTimeouts(h, &t)) return -1;

    DWORD got = 0;
    const DWORD want = (DWORD)(cap > 4096 ? 4096 : cap);
    if (!ReadFile(h, data, want, &got, nullptr)) {
        // 串口拔掉/断开：当作错误，交给上层关闭
        return -1;
    }
    return (int)got;
}

void SerialTransport::close() {
    if (handle_ != nullptr) {
        CloseHandle(asHandle(handle_));
        handle_ = nullptr;
    }
}

#else  // !_WIN32 —— 非 Windows 平台给出可编译的桩，便于在 Linux 上跑协议测试

std::string SerialTransport::listPorts() { return "(本平台不支持串口枚举)"; }

SerialTransport::~SerialTransport() { close(); }

bool SerialTransport::open(const std::string&, int, std::string* error) {
    if (error != nullptr) *error = "本平台暂不支持串口";
    return false;
}
bool SerialTransport::write(const uint8_t*, std::size_t) { return false; }
int SerialTransport::read(uint8_t*, std::size_t, int) { return -1; }
void SerialTransport::close() {}

#endif

}  // namespace el
