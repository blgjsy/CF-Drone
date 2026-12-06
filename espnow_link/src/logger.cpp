#include "logger.h"

#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <system_error>

namespace el {
namespace {

std::tm localNow() {
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
#if defined(_WIN32)
    localtime_s(&tm, &now);
#else
    localtime_r(&now, &tm);
#endif
    return tm;
}

}  // namespace

std::string nowStamp() {
    const std::tm tm = localNow();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count() %
                    1000;
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03d", tm.tm_year + 1900,
                  tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec, (int)ms);
    return std::string(buf);
}

std::string nowDate() {
    const std::tm tm = localNow();
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%04d%02d%02d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday);
    return std::string(buf);
}

Logger::~Logger() { close(); }

bool Logger::open(const std::string& dir, std::string* error) {
    std::lock_guard<std::mutex> lock(mutex_);
    // UTF-8 BOM：Windows 记事本 / Excel / 老编辑器靠它认编码。没有 BOM 的中文
    // UTF-8 会被当成 ANSI(GBK) 打开，看到的就是乱码。
    static const char kUtf8Bom[3] = {(char)0xEF, (char)0xBB, (char)0xBF};
    dir_ = dir.empty() ? std::string("logs") : dir;

    std::error_code ec;
    std::filesystem::create_directories(dir_, ec);
    if (ec && !std::filesystem::is_directory(dir_)) {
        if (error != nullptr) *error = "无法创建日志目录 " + dir_ + "：" + ec.message();
        return false;
    }

    const std::tm tm = localNow();
    char name[64];
    std::snprintf(name, sizeof(name), "espnow_link_%04d%02d%02d_%02d%02d%02d.log",
                  tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
    path_ = (std::filesystem::path(dir_) / name).string();

    file_.open(path_, std::ios::out | std::ios::binary | std::ios::trunc);
    if (!file_.is_open()) {
        if (error != nullptr) *error = "无法写入日志文件 " + path_;
        return false;
    }
    file_.write(kUtf8Bom, 3);

    telemetryPath_ = (std::filesystem::path(dir_) / ("telemetry_" + nowDate() + ".csv")).string();
    telemetryFile_.open(telemetryPath_, std::ios::out | std::ios::binary | std::ios::app);
    std::error_code sizeEc;
    const auto existing = std::filesystem::file_size(telemetryPath_, sizeEc);
    if (sizeEc || existing == 0) {
        telemetryFile_.write(kUtf8Bom, 3);  // 追加模式只在新建时写 BOM / 表头
        if (!telemetryHeader_.empty()) {
            const std::string header = telemetryHeader_ + "\n";
            telemetryFile_.write(header.data(), (std::streamsize)header.size());
            telemetryFile_.flush();
        }
    }
    bytes_ = 3;
    return true;
}

void Logger::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (file_.is_open()) file_.close();
    if (telemetryFile_.is_open()) telemetryFile_.close();
}

void Logger::rotateIfNeeded() {
    if (!file_.is_open()) return;
    if (bytes_ < kRotateBytes) return;
    file_.close();
    std::error_code ec;
    std::filesystem::remove(path_ + ".1", ec);
    std::filesystem::rename(path_, path_ + ".1", ec);
    file_.open(path_, std::ios::out | std::ios::binary | std::ios::trunc);
    bytes_ = 0;
}

void Logger::line(const std::string& tag, const std::string& text) {
    if (!enabled_) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!file_.is_open()) return;

    const std::string row = "[" + nowStamp() + "] [" + tag + "] " + text + "\n";
    file_.write(row.data(), (std::streamsize)row.size());
    file_.flush();
    bytes_ += row.size();
    rotateIfNeeded();
}

void Logger::telemetry(const std::string& text) {
    if (!enabled_) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!telemetryFile_.is_open()) return;
    const std::string row = nowStamp() + "," + text + "\n";
    telemetryFile_.write(row.data(), (std::streamsize)row.size());
    telemetryFile_.flush();
}

}  // namespace el
