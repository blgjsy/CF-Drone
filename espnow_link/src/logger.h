// 日志：会话日志（命令 / 请求 / 回执 / 帧 / 错误）自动落盘，按大小滚动。
// 全部写成 UTF-8，行首带毫秒级时间戳，方便和串口日志对齐。
#pragma once

#include <cstddef>
#include <fstream>
#include <mutex>
#include <string>

namespace el {

class Logger {
public:
    Logger() = default;
    ~Logger();

    // 在 dir 下创建 espnow_link_YYYYmmdd_HHMMSS.log；失败时通过 error 返回原因
    bool open(const std::string& dir, std::string* error);
    void close();

    bool enabled() const { return enabled_; }
    void setEnabled(bool on) { enabled_ = on; }

    // 会话日志：tag 如 "命令"/"请求"/"回执"/"帧"/"错误"
    void line(const std::string& tag, const std::string& text);

    // 遥测/状态类回执另存一份，便于直接做曲线或 Excel 导入
    void telemetry(const std::string& text);

    // 新建遥测 CSV 时写的表头（open 之前设置；行首 time 列由 Logger 自动补）
    void setTelemetryHeader(const std::string& header) { telemetryHeader_ = header; }

    const std::string& path() const { return path_; }
    const std::string& telemetryPath() const { return telemetryPath_; }
    const std::string& dir() const { return dir_; }
    bool isOpen() const { return file_.is_open(); }
    std::size_t writtenBytes() const { return bytes_; }

private:
    void rotateIfNeeded();

    mutable std::mutex mutex_;
    std::ofstream file_;
    std::ofstream telemetryFile_;
    std::string dir_ = "logs";
    std::string path_;
    std::string telemetryPath_;
    std::string telemetryHeader_;
    bool enabled_ = true;
    std::size_t bytes_ = 0;
    static constexpr std::size_t kRotateBytes = 8u * 1024u * 1024u;
};

// 本地时间 "YYYY-mm-dd HH:MM:SS.mmm"
std::string nowStamp();
// 本地日期 "YYYYmmdd"
std::string nowDate();

}  // namespace el
