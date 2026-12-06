// CF-Drone 地面站（原生 Win32 窗口，零第三方依赖）
//
// 设计约束（2026-11-28 与用户约定）：
//   * 不做 HTTP / 网页：直接一个窗口，按钮、输入框、列表都是原生控件；
//   * 一个程序三页签：① 连接向导（配对/密钥/端口）② 仪表（只读监看 + 调参）③ 命令行（全权限）；
//   * 链路只传变量：中文标签/单位/范围都在本地 params.h 里补；
//   * 遥测由后台线程 10Hz 拉取，PostMessage 回 UI 线程画图。
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#define UNICODE
#define _UNICODE

#include <windows.h>
#include <commctrl.h>
#include <commdlg.h>
#include <imm.h>
#include <shellapi.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cwchar>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <sstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "logger.h"
#include "params.h"
#include "station.h"
#include "telemetry.h"

namespace {

// ---------------------------------------------------------------- 版式
// 版式：初值只是「默认尺寸」，真正的位置由 StationApp::layout() 按当前客户区重算，
// 所以窗口可以被拉大拉小、最大化。
int kClientW = 1400;
int kClientH = 900;

int kTabY = 6, kTabH = 26;

int kToolbarY = 42;
int kToolbarH = 28;
int kActionY = 76;   // 首页第二行：解锁/校准/电机测试
int kActionH = 30;

int kLeftX = 8, kLeftY = 116, kLeftW = 420, kLeftH = 690;
int kAttX = 436, kAttY = 116, kAttW = 320, kAttH = 320;
int kChartX = 764, kChartY = 116, kChartW = 628, kChartH = 320;
int kListX = 436, kListY = 446, kListW = 956, kListH = 336;
int kEditY = 754, kEditH = 28;
int kStatusY = 792;

constexpr int kMinClientW = 1100;
constexpr int kMinClientH = 760;

constexpr int kHistory = 300;  // 10Hz × 30 秒

// 控件 ID
enum : int {
    kIdBtnOpen = 1001,
    kIdCmbPort,
    kIdBtnClose,
    kIdBtnRefresh,
    kIdBtnSave,
    kIdEditValue,
    kIdBtnWrite,
    kIdListParams,
    kIdBtnExport,             // 仪表页：导出遥测数据
    kIdBtnReplay,             // 仪表页：导入并重放
    kIdBtnReplayPause,        // 仪表页：暂停/继续重放
    kIdBtnReplaySpeed,        // 仪表页：切换重放倍速

    kIdTab = 1100,
    kIdWizRecvPort,
    kIdWizMac,
    kIdWizKey,
    kIdWizDronePort,
    kIdWizScan,
    kIdWizRun,
    kIdWizLog,
    kIdWizDisconnect,

    kIdCliOutput = 1200,
    kIdCliInput,
    kIdCliSend,
    kIdCliHint,
    kIdCliQuickBase = 1300,   // +0..7 快捷命令
    kIdCliChannel = 1400,     // 命令行页：当前走哪条通道（主控直连 / ESP-NOW）
    kIdCliExport,
    kIdCliHistory,            // 命令行页：显示历史
    kIdCliClear,              // 命令行页：清屏（不删文件）
    kIdWizExport,             // 向导页：导出日志
    kIdWizOpenDir,            // 向导页：打开数据目录
    kIdWizDiag,               // 向导页：只做诊断、不配对
    kIdAboutText = 1500,
    kIdAboutRepo,
    kIdAboutDir,
    kIdAboutTop,              // 关于页：窗口置顶开关
    kIdAboutPcb,              // 关于页：打开电路板页面              // 关于页：窗口置顶开关

    kIdActArm = 1600,         // 首页：解锁
    kIdActDisarm,             // 首页：上锁
    kIdActCalLevel,           // 首页：校准水平
    kIdActCalGyro,            // 首页：校准陀螺
    kIdActMotor1,             // 首页：电机测试 M1
    kIdActMotor2,
    kIdActMotor3,
    kIdActMotor4,
    kIdActMotorStop,
    kIdWizLabelBase = 2100,
};

// 四个页签
enum : int { kPageConnect = 0, kPagePanel = 1, kPageCli = 2, kPageAbout = 3 };

// 自定义消息
constexpr UINT kMsgTelemetry = WM_APP + 1;
constexpr UINT kMsgWizard = WM_APP + 2;
constexpr UINT kMsgCli = WM_APP + 3;
constexpr UINT kMsgPortGone = WM_APP + 5;   // 主控串口被拔掉
constexpr UINT kMsgDetect = WM_APP + 4;  // 端口自动识别完成

// ---------------------------------------------------------------- 小工具
// 命令行页的快捷按钮：显示名与发给无人机的命令一一对应
struct QuickCmd {
    const char* label;
    const char* cmd;
};
const QuickCmd kQuickCmds[8] = {
    {"状态 st", "st"},  {"IMU", "imu"},    {"传感器", "sen"}, {"PID", "pid"},
    {"配置", "cfg"},    {"链路", "espnow"}, {"帮助", "help"},  {"日志", "log"}};

std::wstring U8(const std::string& text) {
    if (text.empty()) return std::wstring();
    const int need = ::MultiByteToWideChar(CP_UTF8, 0, text.c_str(), (int)text.size(), nullptr, 0);
    std::wstring out((std::size_t)(need > 0 ? need : 0), L'\0');
    if (need > 0) ::MultiByteToWideChar(CP_UTF8, 0, text.c_str(), (int)text.size(), &out[0], need);
    return out;
}

std::string Format(const char* fmt, ...) {
    char buf[1024];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    return std::string(buf);
}

// 从 SerialTransport::listPorts() 的 "COM7(名称)  COM6(名称)" 里取出端口名
std::vector<std::string> ExtractPorts(const std::string& text) {
    std::vector<std::string> ports;
    for (std::size_t i = 0; i + 3 < text.size(); ++i) {
        if (text.compare(i, 3, "COM") != 0) continue;
        std::size_t j = i + 3;
        while (j < text.size() && text[j] >= '0' && text[j] <= '9') ++j;
        if (j == i + 3) continue;
        ports.push_back(text.substr(i, j - i));
        i = j;
    }
    return ports;
}

struct TelemetryBox {
    bool ok = false;
    bool idle = false;  // 没连链路：既不算成功也不算失败
    el::Telemetry tele;
    std::string error;
};

}  // namespace

// ---------------------------------------------------------------- 应用
struct StationApp {
    HINSTANCE inst = nullptr;
    HWND hwnd = nullptr;

    el::Station station;
    el::Logger log;
    std::mutex stationMutex;  // 所有 station 调用串行化（后台线程 + 按钮）
    std::atomic<bool> running{false};
    std::thread worker;

    HFONT fontBody = nullptr;
    HFONT fontMono = nullptr;
    HFONT fontTitle = nullptr;
    HFONT fontBig = nullptr;
    HBRUSH brushBg = nullptr;

    // 最近一次遥测
    bool haveTele = false;
    el::Telemetry tele;
    std::deque<float> histRoll, histPitch, histYaw;
    std::deque<el::Telemetry> teleHistory;  // 「导出遥测」用（最近 30 分钟，10Hz 上限）
    // 重放
    bool replayRunning = false;
    bool replayPaused = false;
    int replaySpeed = 1;               // 1x / 2x / 4x / 0.5x（用整数倍 + 半速标志）
    bool replayHalf = false;
    std::size_t replayIndex = 0;
    std::vector<el::Telemetry> replayFrames;
    std::thread replayThread;
    std::atomic<bool> replayStop{false};

    // 参数
    std::vector<std::pair<uint16_t, float>> params;
    int selectedRow = -1;

    // 状态文字
    std::string message = "正在启动内置模拟……";
    COLORREF messageColor = RGB(40, 40, 40);
    std::string linkText = "链路：未连接";
    int logTicks = 0;
    int failStreak = 0;

    HWND cmbPort = nullptr, editValue = nullptr, listParams = nullptr;

    // ---- 三页签 ----
    int page = kPageConnect;
    HWND tab = nullptr;
    HWND cmbRecvPort = nullptr, editMac = nullptr, editKey = nullptr, cmbDronePort = nullptr;
    HWND editWizardLog = nullptr;
    HWND editCliOut = nullptr, editCliIn = nullptr;
    std::vector<int> pagePanelIds;   // 仪表页的控件，切页时统一显隐
    std::vector<int> pageWizardIds;
    std::vector<int> pageCliIds;
    std::vector<int> pageAboutIds;

    // 连接配置（持久化到 %USERPROFILE%\.ESP32-Drone-Data\config.ini）
    std::string cfgRecvPort, cfgMac, cfgKey = "CF-Drone-EL-2026", cfgDronePort;
    std::string configPath;

    // ---- 持久化目录：数据、日志、历史全部落在这里，下次自动读回 ----
    std::string dataDir;      // %USERPROFILE%\.ESP32-Drone-Data
    std::string logDir;       // dataDir\logs
    std::string historyPath;      // dataDir\cli_history.txt（↑↓ 用的精简版）
    std::string inputLogPath;     // dataDir\cli_input.log（只记输入的命令）
    std::string transcriptPath;   // dataDir\cli_transcript.log（命令 + 输出）
    std::string wizardLogPath;  // dataDir\wizard.log
    void initDataDir();
    void loadHistory();
    void saveHistory();
    void logCliInput(const std::string& command);
    void logCliTranscript(const std::string& text);
    void appendWizardFile(const std::string& text);
    void exportLogs();
    void exportTelemetryData();
    void startReplay();
    void stopReplay();
    void toggleReplayPause();
    void cycleReplaySpeed();
    std::string replayStatus() const;
    std::string lastExportPath;
    bool replayActive() const { return replayRunning; }
    void openDataDir();
    std::string channelName() const;  // 「主控直连 COM6」/「ESP-NOW」/「未连接」
    void refreshChannelLabel();
    void loadConfig();
    void saveConfig();
    void setPage(int newPage);
    void layout();  // 按当前客户区重排所有控件（窗口可缩放）
    void applyPageVisibility();
    void runWizard();        // 后台线程：同步密钥 + 读 MAC + 配对
    void autoDetectPorts(std::vector<std::string> ports);  // 后台线程：分清主控口 / 接收机口
    void appendWizardLog(const std::string& text);
    void sendCliCommand();   // 后台线程：从输入框取一条命令执行（按钮/回车共用）
    void sendCliCommand(const std::string& command, bool echo);  // 后台线程：执行指定命令
    void runCliCommand(const std::string& command);              // UI 线程入口：起后台线程
    std::vector<std::string> cliHistory;  // ↑↓ 翻历史，最新在末尾
    int cliHistoryPos = -1;               // -1 = 不在浏览历史（编辑框里是用户正在敲的）

    std::string cliPending;  // 交给后台线程的命令（避免它再读控件）
    void appendCliOutput(const std::string& text);

    bool windowTopmost = false;
    bool diagOnly = false;
    std::string detectedRecv, detectedDrone, detectedMac;  // 「扫描端口」的探测结果   // 「只做诊断」：不配对、不改密钥
    std::thread bgThread;
    std::atomic<bool> bgBusy{false};

    bool init(HINSTANCE hInst);
    void createControls();
    void startWorker();
    void stopWorker();
    void workerLoop();
    int portTick = 0;         // worker 里分频用：每 10 次（1 秒）查一次串口还在不在
    void refreshParams();
    void populateList();
    void applyParamWrite();
    void openSerial();
    void applyTelemetry(const TelemetryBox& box);

    // 自检（--selftest）：不显示窗口，但走真实控件与真实链路
    int selfTestStep = -1;
    int selfTestFails = 0;
    std::string selfTestReport;
    void beginSelfTest();
    void stepSelfTest();
    void selfTestCheck(bool ok, const std::string& what);

    void paintAll(HWND hwnd, HDC target);
    void drawTelemetryPanel(HDC dc, RECT panel);
    void drawAttitude(HDC dc, RECT panel);
    void drawChart(HDC dc, RECT panel);
    void drawStatus(HDC dc);
    void drawToolbarText(HDC dc);

    LRESULT handle(UINT msg, WPARAM wp, LPARAM lp);

    void setMessage(const std::string& text, COLORREF color = RGB(40, 40, 40)) {
        message = text;
        messageColor = color;
        InvalidateRect(hwnd, nullptr, FALSE);
    }
};

namespace {
StationApp* g_app = nullptr;
int g_selfTestExit = 0;

void FillRound(HDC dc, RECT r, COLORREF fill, COLORREF border) {
    HBRUSH b = CreateSolidBrush(fill);
    HPEN p = CreatePen(PS_SOLID, 1, border);
    HGDIOBJ oldB = SelectObject(dc, b);
    HGDIOBJ oldP = SelectObject(dc, p);
    RoundRect(dc, r.left, r.top, r.right, r.bottom, 12, 12);
    SelectObject(dc, oldB);
    SelectObject(dc, oldP);
    DeleteObject(b);
    DeleteObject(p);
}

void Text(HDC dc, const std::wstring& s, int x, int y, int w, COLORREF color, HFONT font,
          UINT flags = DT_LEFT | DT_SINGLELINE) {
    HGDIOBJ old = SelectObject(dc, font);
    SetTextColor(dc, color);
    SetBkMode(dc, TRANSPARENT);
    RECT r{x, y, x + w, y + 200};
    DrawTextW(dc, s.c_str(), (int)s.size(), &r, flags | DT_NOPREFIX);
    SelectObject(dc, old);
}

void TextR(HDC dc, const std::wstring& s, int x, int y, int w, COLORREF color, HFONT font) {
    Text(dc, s, x, y, w, color, font, DT_RIGHT | DT_SINGLELINE);
}
}  // namespace

LRESULT CALLBACK EditSubclass(HWND, UINT, WPARAM, LPARAM, UINT_PTR, DWORD_PTR);
LRESULT CALLBACK CliEditSubclass(HWND, UINT, WPARAM, LPARAM, UINT_PTR, DWORD_PTR);

bool StationApp::init(HINSTANCE hInst) {
    inst = hInst;
    brushBg = CreateSolidBrush(RGB(255, 255, 255));

    fontBody = CreateFontW(-14, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET, OUT_TT_PRECIS,
                           CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE,
                           L"Microsoft YaHei UI");
    fontMono = CreateFontW(-15, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET, OUT_TT_PRECIS,
                           CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, FIXED_PITCH | FF_MODERN,
                           L"Consolas");
    fontTitle = CreateFontW(-15, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, OUT_TT_PRECIS,
                            CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE,
                            L"Microsoft YaHei UI");
    fontBig = CreateFontW(-24, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, OUT_TT_PRECIS,
                          CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE,
                          L"Consolas");

    initDataDir();
    loadHistory();

    std::string logError;
    log.setTelemetryHeader("time," + el::telemetryCsvHeader());
    if (log.open(logDir, &logError)) {
        log.line("会话", "地面站窗口启动，数据目录 " + dataDir);
    }

    // 不再默认进本地模拟：没连真机就是「未连接」，由向导或「打开串口」建链路。
    // （模拟器只在 --selftest 里用，见 beginSelfTest。）
    loadConfig();
    message = "未连接：先到「① 连接向导」填串口和密钥，再点「一键配置并连接」";
    messageColor = RGB(80, 86, 98);
    return true;
}

void StationApp::createControls() {
    const DWORD btnStyle = WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON;
    const DWORD editStyle = WS_CHILD | WS_VISIBLE | WS_BORDER | ES_AUTOHSCROLL;

    // ---- 页签 ----
    tab = CreateWindowExW(0, WC_TABCONTROLW, L"", WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS,
                          8, kTabY, kClientW - 16, kTabH, hwnd, (HMENU)(INT_PTR)kIdTab, inst, nullptr);
    {
        struct TabDef {
            const wchar_t* text;
        } defs[] = {{L"① 连接向导"}, {L"② 首页"}, {L"③ 命令行（全权限）"}, {L"④ 关于"}};
        for (int i = 0; i < 4; ++i) {
            TCITEMW item{};
            item.mask = TCIF_TEXT;
            item.pszText = const_cast<wchar_t*>(defs[i].text);
            TabCtrl_InsertItem(tab, i, &item);
        }
        SendMessageW(tab, WM_SETFONT, (WPARAM)fontBody, TRUE);
    }

    std::vector<std::string> ports;
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        ports = ExtractPorts(el::Station::listPorts());
    }

    // ---------------- ① 连接向导 ----------------
    int labelId = kIdWizLabelBase;
    auto mkLabel = [&](const wchar_t* text, int x, int y, int w) {
        HWND h = CreateWindowW(L"STATIC", text, WS_CHILD | WS_VISIBLE, x, y, w, 20, hwnd,
                               (HMENU)(INT_PTR)(labelId++), inst, nullptr);
        SendMessageW(h, WM_SETFONT, (WPARAM)fontBody, TRUE);
        return (int)(labelId - 1);
    };
    const int lblRecv = mkLabel(L"接收机串口（S3 的 COM 口或 USB 口都行）", 12, 84, 240);
    cmbRecvPort = CreateWindowW(WC_COMBOBOXW, L"", WS_CHILD | WS_VISIBLE | CBS_DROPDOWN | WS_VSCROLL,
                                258, 80, 140, 200, hwnd, (HMENU)(INT_PTR)kIdWizRecvPort, inst, nullptr);
    CreateWindowW(L"BUTTON", L"扫描端口", btnStyle, 408, 80, 90, 24, hwnd,
                  (HMENU)(INT_PTR)kIdWizScan, inst, nullptr);

    const int lblMac = mkLabel(L"无人机主控 MAC（可留空）", 12, 120, 240);
    editMac = CreateWindowW(L"EDIT", L"", editStyle, 258, 116, 240, 24, hwnd,
                            (HMENU)(INT_PTR)kIdWizMac, inst, nullptr);

    const int lblKey = mkLabel(L"链路密钥（两端一致）", 12, 156, 240);
    editKey = CreateWindowW(L"EDIT", L"", editStyle, 258, 152, 320, 24, hwnd,
                            (HMENU)(INT_PTR)kIdWizKey, inst, nullptr);

    const int lblDrone = mkLabel(L"主控串口（可选，用于自动同步密钥）", 12, 192, 300);
    cmbDronePort = CreateWindowW(WC_COMBOBOXW, L"", WS_CHILD | WS_VISIBLE | CBS_DROPDOWN | WS_VSCROLL,
                                 320, 188, 140, 200, hwnd, (HMENU)(INT_PTR)kIdWizDronePort, inst,
                                 nullptr);

    CreateWindowW(L"BUTTON", L"一键配置并连接", btnStyle, 12, 224, 180, 34, hwnd,
                  (HMENU)(INT_PTR)kIdWizRun, inst, nullptr);
    CreateWindowW(L"BUTTON", L"只做诊断", btnStyle, 200, 224, 96, 34, hwnd,
                  (HMENU)(INT_PTR)kIdWizDiag, inst, nullptr);
    CreateWindowW(L"BUTTON", L"断开链路", btnStyle, 304, 224, 96, 34, hwnd,
                  (HMENU)(INT_PTR)kIdWizDisconnect, inst, nullptr);
    CreateWindowW(L"BUTTON", L"导出日志", btnStyle, 408, 224, 96, 34, hwnd,
                  (HMENU)(INT_PTR)kIdWizExport, inst, nullptr);
    CreateWindowW(L"BUTTON", L"打开数据目录", btnStyle, 512, 224, 120, 34, hwnd,
                  (HMENU)(INT_PTR)kIdWizOpenDir, inst, nullptr);

    editWizardLog = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", L"",
                                    WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_READONLY,
                                    12, 272, kClientW - 24, kClientH - 292, hwnd,
                                    (HMENU)(INT_PTR)kIdWizLog, inst, nullptr);
    pageWizardIds = {kIdWizRecvPort, kIdWizMac, kIdWizKey, kIdWizDronePort, kIdWizScan, kIdWizRun,
                     kIdWizLog, kIdWizDisconnect, kIdWizDiag, kIdWizExport, kIdWizOpenDir,
                     lblRecv, lblMac, lblKey, lblDrone};
    SetWindowTextW(editWizardLog,
                   L"第一次用，按这个顺序走：\r\n"
                   L"  1. 接收机串口：选 ESP32-S3 桥接板那个 COM 口（插上 S3 后点「扫描端口」能看到）\r\n"
                   L"  2. 无人机主控 MAC：可留空；填了就会拿它和无人机自述的 MAC 比对，防止连错机器\r\n"
                   L"  3. 链路密钥：8~16 位，必须和无人机里的一致（默认 CF-Drone-EL-2026）\r\n"
                   L"  4. 主控串口（可选）：把 ESP32 主控用 USB 直接插电脑，选它的 COM，"
                   L"程序会顺手把密钥写进无人机并验证配对\r\n"
                   L"  5. 点「一键配置并连接」——配对成功后可以直接切到\r\n"
                   L"     「③ 命令行」远程执行无人机上的任意 CLI 命令（st / imu / sen / pid / cfg / mt / arm …）\r\n\r\n"
                   L"配对只需要做一次，之后每次上电直接「一键配置并连接」即可。\r\n");

    // ---------------- ② 仪表 ----------------
    CreateWindowW(L"BUTTON", L"打开串口", btnStyle, 8, kToolbarY, 88, kToolbarH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnOpen, inst, nullptr);
    CreateWindowW(L"BUTTON", L"关闭链路", btnStyle, 104, kToolbarY, 88, kToolbarH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnClose, inst, nullptr);
    CreateWindowW(L"BUTTON", L"刷新参数", btnStyle, 200, kToolbarY, 88, kToolbarH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnRefresh, inst, nullptr);
    CreateWindowW(L"BUTTON", L"保存到 NVS", btnStyle, 296, kToolbarY, 104, kToolbarH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnSave, inst, nullptr);

    cmbPort = CreateWindowW(WC_COMBOBOXW, L"", WS_CHILD | WS_VISIBLE | CBS_DROPDOWN | WS_VSCROLL,
                            410, kToolbarY, 132, 200, hwnd, (HMENU)(INT_PTR)kIdCmbPort, inst, nullptr);

    editValue = CreateWindowW(L"EDIT", L"", editStyle, kListX + 96, kEditY, 130, kEditH, hwnd,
                              (HMENU)(INT_PTR)kIdEditValue, inst, nullptr);
    CreateWindowW(L"BUTTON", L"写入选中参数", btnStyle, kListX + 236, kEditY, 120, kEditH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnWrite, inst, nullptr);

    listParams = CreateWindowExW(WS_EX_CLIENTEDGE, WC_LISTVIEWW, L"",
                                 WS_CHILD | WS_VISIBLE | LVS_REPORT | LVS_SINGLESEL |
                                     LVS_SHOWSELALWAYS | WS_TABSTOP,
                                 kListX, kListY, kListW, kListH, hwnd, (HMENU)(INT_PTR)kIdListParams,
                                 inst, nullptr);
    ListView_SetExtendedListViewStyle(listParams, LVS_EX_FULLROWSELECT | LVS_EX_GRIDLINES);

    struct Col {
        const wchar_t* title;
        int width;
    } cols[] = {{L"ID", 64},  {L"名称", 150}, {L"中文", 160}, {L"当前值", 90},
                {L"单位", 50}, {L"默认值", 90}, {L"允许范围", 170}};
    for (int i = 0; i < 7; ++i) {
        LVCOLUMNW col{};
        col.mask = LVCF_TEXT | LVCF_WIDTH | LVCF_SUBITEM;
        col.pszText = const_cast<wchar_t*>(cols[i].title);
        col.cx = cols[i].width;
        col.iSubItem = i;
        ListView_InsertColumn(listParams, i, &col);
    }

    CreateWindowW(L"BUTTON", L"导出遥测", btnStyle, kClientW - 420, kToolbarY, 96, kToolbarH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnExport, inst, nullptr);
    CreateWindowW(L"BUTTON", L"重放…", btnStyle, kClientW - 316, kToolbarY, 96, kToolbarH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnReplay, inst, nullptr);
    CreateWindowW(L"BUTTON", L"暂停", btnStyle, kClientW - 212, kToolbarY, 96, kToolbarH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnReplayPause, inst, nullptr);
    CreateWindowW(L"BUTTON", L"1x", btnStyle, kClientW - 108, kToolbarY, 96, kToolbarH, hwnd,
                  (HMENU)(INT_PTR)kIdBtnReplaySpeed, inst, nullptr);

    // 首页的第二行：网页里那几个常用动作，直接做成按钮（KILL 仍只在命令行页）
    CreateWindowW(L"BUTTON", L"解锁 ARM", btnStyle, 8, kActionY, 96, kActionH, hwnd,
                  (HMENU)(INT_PTR)kIdActArm, inst, nullptr);
    CreateWindowW(L"BUTTON", L"上锁 DISARM", btnStyle, 112, kActionY, 112, kActionH, hwnd,
                  (HMENU)(INT_PTR)kIdActDisarm, inst, nullptr);
    CreateWindowW(L"BUTTON", L"校准水平", btnStyle, 232, kActionY, 96, kActionH, hwnd,
                  (HMENU)(INT_PTR)kIdActCalLevel, inst, nullptr);
    CreateWindowW(L"BUTTON", L"校准陀螺", btnStyle, 336, kActionY, 96, kActionH, hwnd,
                  (HMENU)(INT_PTR)kIdActCalGyro, inst, nullptr);
    {
        const wchar_t* motorLabels[4] = {L"M1 5%", L"M2 5%", L"M3 5%", L"M4 5%"};
        const int motorIds[4] = {kIdActMotor1, kIdActMotor2, kIdActMotor3, kIdActMotor4};
        for (int i = 0; i < 4; ++i) {
            CreateWindowW(L"BUTTON", motorLabels[i], btnStyle, 444 + i * 72, kActionY, 64, kActionH,
                          hwnd, (HMENU)(INT_PTR)motorIds[i], inst, nullptr);
        }
        CreateWindowW(L"BUTTON", L"停止测试", btnStyle, 736, kActionY, 88, kActionH, hwnd,
                      (HMENU)(INT_PTR)kIdActMotorStop, inst, nullptr);
    }

    pagePanelIds = {kIdBtnOpen, kIdBtnClose, kIdBtnRefresh, kIdBtnSave, kIdCmbPort,
                    kIdEditValue, kIdBtnWrite, kIdListParams, kIdBtnExport, kIdBtnReplay,
                    kIdBtnReplayPause, kIdBtnReplaySpeed,
                    kIdActArm, kIdActDisarm, kIdActCalLevel, kIdActCalGyro,
                    kIdActMotor1, kIdActMotor2, kIdActMotor3, kIdActMotor4, kIdActMotorStop};

    // ---------------- ③ 命令行 ----------------
    {
        int x = 8;
        for (int i = 0; i < 8; ++i) {
            const int w = 96;
            HWND b = CreateWindowW(L"BUTTON", U8(kQuickCmds[i].label).c_str(),
                                   WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, x, kToolbarY, w, 26,
                                   hwnd, (HMENU)(INT_PTR)(kIdCliQuickBase + i), inst, nullptr);
            SendMessageW(b, WM_SETFONT, (WPARAM)fontBody, TRUE);
            x += w + 4;
        }
    }
    editCliOut = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", L"",
                                 WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_READONLY,
                                 8, kToolbarY + 32, kClientW - 16, kClientH - 160, hwnd,
                                 (HMENU)(INT_PTR)kIdCliOutput, inst, nullptr);
    SetWindowTextW(editCliOut,
                   L"这里显示无人机的原始 CLI 输出（和串口里看到的逐字节一致）。\r\n"
                   L"先到「① 连接向导」配好串口和密钥；连上以后输入命令回车或点「发送」。\r\n\r\n"
                   L"常用：st（状态）/ imu / sen / pid / cfg / telem / espnow\r\n"
                   L"高危（只在这个页签给）：arm / disarm / kill / cal level / cal gyro / save / mt 0 300 2000\r\n");
    editCliIn = CreateWindowW(L"EDIT", L"", editStyle, 8, kClientH - 84, kClientW - 260, 32, hwnd,
                              (HMENU)(INT_PTR)kIdCliInput, inst, nullptr);
    CreateWindowW(L"BUTTON", L"发送", btnStyle, kClientW - 244, kClientH - 84, 88, 32, hwnd,
                  (HMENU)(INT_PTR)kIdCliSend, inst, nullptr);
    CreateWindowW(L"BUTTON", L"历史", btnStyle, kClientW - 288, kClientH - 84, 88, 32, hwnd,
                  (HMENU)(INT_PTR)kIdCliHistory, inst, nullptr);
    CreateWindowW(L"BUTTON", L"清屏", btnStyle, kClientW - 192, kClientH - 84, 80, 32, hwnd,
                  (HMENU)(INT_PTR)kIdCliClear, inst, nullptr);
    CreateWindowW(L"BUTTON", L"导出日志", btnStyle, kClientW - 104, kClientH - 84, 96, 32, hwnd,
                  (HMENU)(INT_PTR)kIdCliExport, inst, nullptr);
    {
        HWND hint = CreateWindowW(L"STATIC",
                                  L"语法与无人机串口完全一致：st / imu / sen / pid / cfg / mt 0 300 2000 …"
                                  L"全权限：arm / disarm / kill / cal / save 也在这里",
                                  WS_CHILD | WS_VISIBLE, 8, kClientH - 44, kClientW - 16, 20, hwnd,
                                  (HMENU)(INT_PTR)kIdCliHint, inst, nullptr);
        SendMessageW(hint, WM_SETFONT, (WPARAM)fontBody, TRUE);
    }
    {
        HWND ch = CreateWindowW(L"STATIC", L"通道：未连接", WS_CHILD | WS_VISIBLE,
                                kClientW - 420, kToolbarY, 412, 26, hwnd,
                                (HMENU)(INT_PTR)kIdCliChannel, inst, nullptr);
        SendMessageW(ch, WM_SETFONT, (WPARAM)fontBody, TRUE);
    }
    pageCliIds = {kIdCliOutput, kIdCliInput, kIdCliSend, kIdCliHint, kIdCliChannel, kIdCliExport,
                  kIdCliHistory, kIdCliClear};
    for (int i = 0; i < 8; ++i) pageCliIds.push_back(kIdCliQuickBase + i);

    // ---------------- ④ 关于 ----------------
    {
        const std::string about =
            "CF-Drone 地面站  v1.0\r\n"
            "ESP-NOW 250 字节定长链路 · ESP32 主控 + ESP32-S3 桥接\r\n"
            "\r\n"
            "作者：Gemr\r\n"
            "项目仓库：https://github.com/blgjsy/CF-Drone\r\n"
            "电路板：https://oshwhub.com/malagis/esp32-mini-plane\r\n"
            "\r\n"
            "由 DeepSeek 和 GMH 提供支持\r\n"
            "\r\n"
            "──── 这个程序做什么 ────\r\n"
            "① 连接向导：接收机串口 + 主控 MAC + 密钥，可选主控 USB 口自动同步密钥并配对\r\n"
            "② 首页：遥测、姿态仪、30 秒曲线、全部传感器原始量、22 项参数读写、常用动作按钮\r\n"
            "③ 命令行：远程执行无人机上的任意 CLI 命令，语法与串口完全一致（全权限）\r\n"
            "\r\n"
            "──── 权限边界 ────\r\n"
            "首页的动作按钮就是网页上那几个（解锁/上锁/校准/电机测试），KILL 仍只在命令行页；\r\n"
            "避免鼠标误点让桨叶转起来。\r\n"
            "\r\n"
            "──── 数据保存在哪 ────\r\n" +
            dataDir + "\\\r\n"
            "  logs\\            会话日志 + 遥测 CSV（每次启动一份，永久保留）\r\n"
            "  cli_history.txt  命令行历史（↑↓ 翻，重开程序还在）\r\n"
            "  wizard.log       每次连接向导的完整记录（带时间戳）\r\n"
            "  config.ini       串口/MAC/密钥（下次启动自动读回）\r\n"
            "  exports\\        点「导出日志」生成的快照\r\n";
        HWND aboutText = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", U8(about).c_str(),
                                         WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE |
                                             ES_READONLY,
                                         12, 42, kClientW - 24, kClientH - 160, hwnd,
                                         (HMENU)(INT_PTR)kIdAboutText, inst, nullptr);
        (void)aboutText;
        CreateWindowW(L"BUTTON", L"打开数据目录", btnStyle, 12, kClientH - 104, 140, 34, hwnd,
                      (HMENU)(INT_PTR)kIdAboutDir, inst, nullptr);
        CreateWindowW(L"BUTTON", L"打开项目仓库", btnStyle, 160, kClientH - 104, 132, 34, hwnd,
                      (HMENU)(INT_PTR)kIdAboutRepo, inst, nullptr);
        CreateWindowW(L"BUTTON", L"打开电路板", btnStyle, 300, kClientH - 104, 132, 34, hwnd,
                      (HMENU)(INT_PTR)kIdAboutPcb, inst, nullptr);
        CreateWindowW(L"BUTTON", L"窗口置顶：关", btnStyle, kClientW - 170, kClientH - 144, 158, 34,
                      hwnd, (HMENU)(INT_PTR)kIdAboutTop, inst, nullptr);
        pageAboutIds = {kIdAboutText, kIdAboutDir, kIdAboutRepo, kIdAboutPcb, kIdAboutTop};
    }

    // 字体
    SetWindowSubclass(editValue, EditSubclass, 1, reinterpret_cast<DWORD_PTR>(this));
    SetWindowSubclass(editCliIn, CliEditSubclass, 2, reinterpret_cast<DWORD_PTR>(this));
    for (HWND h : {cmbPort, cmbRecvPort, cmbDronePort, editMac, editKey}) {
        if (h) SendMessageW(h, WM_SETFONT, (WPARAM)fontBody, TRUE);
    }
    if (HWND about = GetDlgItem(hwnd, kIdAboutText)) {
        SendMessageW(about, WM_SETFONT, (WPARAM)fontBody, TRUE);  // Consolas 缺 ①②③ 与 ·，正文用雅黑
    }
    for (HWND h : {editValue, listParams, editWizardLog, editCliOut, editCliIn}) {
        if (h) SendMessageW(h, WM_SETFONT, (WPARAM)fontMono, TRUE);
    }

    // 端口下拉：三个下拉都填同一份列表
    for (HWND h : {cmbPort, cmbRecvPort, cmbDronePort}) {
        if (!h) continue;
        for (const std::string& p : ports) {
            SendMessageW(h, CB_ADDSTRING, 0, (LPARAM)U8(p).c_str());
        }
    }
    if (!ports.empty()) {
        SendMessageW(cmbPort, CB_SETCURSEL, 0, 0);
        SendMessageW(cmbRecvPort, CB_SETCURSEL, 0, 0);
    }

    // 回填配置文件里的值
    if (!cfgRecvPort.empty()) SetWindowTextW(cmbRecvPort, U8(cfgRecvPort).c_str());
    if (!cfgDronePort.empty()) SetWindowTextW(cmbDronePort, U8(cfgDronePort).c_str());
    SetWindowTextW(editMac, U8(cfgMac).c_str());
    SetWindowTextW(editKey, U8(cfgKey).c_str());

    layout();  // 先按客户区排一遍，再决定哪些页签的控件可见
    applyPageVisibility();
}

// 按当前客户区重排：窗口拉大时遥测面板变高、曲线变宽、参数表变大。
void StationApp::layout() {
    RECT rc{};
    GetClientRect(hwnd, &rc);
    kClientW = rc.right > kMinClientW ? rc.right : kMinClientW;
    kClientH = rc.bottom > kMinClientH ? rc.bottom : kMinClientH;

    kToolbarY = 42;
    kToolbarH = 28;
    kLeftX = 8;
    kLeftY = 78;
    kLeftW = kClientW / 3;
    if (kLeftW < 380) kLeftW = 380;
    if (kLeftW > 470) kLeftW = 470;
    kLeftH = kClientH - kLeftY - 122;

    kAttX = kLeftX + kLeftW + 16;
    kAttY = 78;
    kAttW = 320;
    kAttH = 320;

    kChartX = kAttX + kAttW + 16;
    kChartY = 78;
    kChartW = kClientW - kChartX - 12;
    kChartH = 320;

    kListX = kAttX;
    kListY = kAttY + kAttH + 18;
    kListW = kClientW - kListX - 12;
    kListH = (kClientH - 122) - kListY;
    if (kListH < 120) kListH = 120;

    kEditY = kClientH - 104;
    kEditH = 28;
    kStatusY = kClientH - 40;

    auto move = [&](int id, int x, int y, int w, int h) {
        if (HWND c = GetDlgItem(hwnd, id)) MoveWindow(c, x, y, w, h, TRUE);
    };

    if (tab) MoveWindow(tab, 8, kTabY, kClientW - 16, kTabH, TRUE);

    // ---- ① 向导：上半固定，日志框跟着窗口长 ----
    move(kIdWizRecvPort, 258, 80, 140, 200);
    move(kIdWizScan, 408, 80, 90, 24);
    move(kIdWizMac, 258, 116, 240, 24);
    move(kIdWizKey, 258, 152, 320, 24);
    move(kIdWizDronePort, 320, 188, 140, 200);
    move(kIdWizRun, 12, 224, 180, 34);
    move(kIdWizDiag, 200, 224, 96, 34);
    move(kIdWizDisconnect, 304, 224, 96, 34);
    move(kIdWizExport, 408, 224, 96, 34);
    move(kIdWizOpenDir, 512, 224, 120, 34);
    move(kIdWizLabelBase + 0, 12, 84, 240, 20);
    move(kIdWizLabelBase + 1, 12, 120, 240, 20);
    move(kIdWizLabelBase + 2, 12, 156, 240, 20);
    move(kIdWizLabelBase + 3, 12, 192, 300, 20);
    move(kIdWizLog, 12, 272, kClientW - 24, kClientH - 292);

    // ---- ② 仪表 ----
    move(kIdBtnOpen, 8, kToolbarY, 88, kToolbarH);
    move(kIdBtnClose, 104, kToolbarY, 88, kToolbarH);
    move(kIdBtnRefresh, 200, kToolbarY, 88, kToolbarH);
    move(kIdBtnSave, 296, kToolbarY, 104, kToolbarH);
    move(kIdCmbPort, 410, kToolbarY, 132, 200);
    move(kIdBtnReplaySpeed, kClientW - 108, kToolbarY, 96, kToolbarH);
    move(kIdBtnReplayPause, kClientW - 212, kToolbarY, 96, kToolbarH);
    move(kIdBtnReplay, kClientW - 316, kToolbarY, 96, kToolbarH);
    move(kIdBtnExport, kClientW - 420, kToolbarY, 96, kToolbarH);
    move(kIdActArm, 8, kActionY, 96, kActionH);
    move(kIdActDisarm, 112, kActionY, 112, kActionH);
    move(kIdActCalLevel, 232, kActionY, 96, kActionH);
    move(kIdActCalGyro, 336, kActionY, 96, kActionH);
    for (int i = 0; i < 4; ++i) move(kIdActMotor1 + i, 444 + i * 72, kActionY, 64, kActionH);
    move(kIdActMotorStop, 736, kActionY, 88, kActionH);

    move(kIdListParams, kListX, kListY, kListW, kListH);
    move(kIdEditValue, kListX + 96, kEditY, 130, kEditH);
    move(kIdBtnWrite, kListX + 236, kEditY, 120, kEditH);

    // ---- ③ 命令行 ----
    for (int i = 0; i < 8; ++i) {
        move(kIdCliQuickBase + i, 8 + i * 100, kToolbarY, 96, 26);
    }
    move(kIdCliChannel, kClientW - 420, kToolbarY, 412, 26);
    move(kIdCliOutput, 8, kToolbarY + 32, kClientW - 16, kClientH - 210);
    move(kIdCliInput, 8, kClientH - 84, kClientW - 400, 32);
    move(kIdCliSend, kClientW - 384, kClientH - 84, 88, 32);
    move(kIdCliHistory, kClientW - 288, kClientH - 84, 88, 32);
    move(kIdCliClear, kClientW - 192, kClientH - 84, 80, 32);
    move(kIdCliExport, kClientW - 104, kClientH - 84, 96, 32);
    move(kIdCliHint, 8, kClientH - 44, kClientW - 16, 20);

    // ---- ④ 关于 ----
    move(kIdAboutText, 12, 42, kClientW - 24, kClientH - 200);
    move(kIdAboutDir, 12, kClientH - 144, 140, 34);
    move(kIdAboutRepo, 160, kClientH - 144, 132, 34);
    move(kIdAboutPcb, 300, kClientH - 144, 132, 34);
    move(kIdAboutTop, kClientW - 170, kClientH - 144, 158, 34);
}

void StationApp::refreshChannelLabel() {
    if (!hwnd) return;
    SetWindowTextW(GetDlgItem(hwnd, kIdCliChannel), U8("通道：" + channelName()).c_str());
}

void StationApp::setPage(int newPage) {
    if (newPage < 0 || newPage > kPageAbout) return;
    page = newPage;
    if (tab) {
        TabCtrl_SetCurSel(tab, page);
        InvalidateRect(tab, nullptr, TRUE);  // 不重绘的话选中态还停在旧页签上
    }
    refreshChannelLabel();
    applyPageVisibility();
}

void StationApp::applyPageVisibility() {
    auto show = [&](const std::vector<int>& ids, bool visible) {
        for (int id : ids) {
            HWND h = GetDlgItem(hwnd, id);
            if (h) ShowWindow(h, visible ? SW_SHOW : SW_HIDE);
        }
    };
    show(pageWizardIds, page == kPageConnect);
    show(pagePanelIds, page == kPagePanel);
    show(pageCliIds, page == kPageCli);
    show(pageAboutIds, page == kPageAbout);
    InvalidateRect(hwnd, nullptr, TRUE);
}

void StationApp::initDataDir() {
    const char* home = std::getenv("USERPROFILE");
    std::string base = (home != nullptr && home[0] != '\0') ? std::string(home) : std::string(".");
    dataDir = base + "\\.ESP32-Drone-Data";
    logDir = dataDir + "\\logs";
    historyPath = dataDir + "\\cli_history.txt";
    inputLogPath = dataDir + "\\cli_input.log";
    transcriptPath = dataDir + "\\cli_transcript.log";
    wizardLogPath = dataDir + "\\wizard.log";
    configPath = dataDir + "\\config.ini";
    ::CreateDirectoryA(dataDir.c_str(), nullptr);
    ::CreateDirectoryA(logDir.c_str(), nullptr);
    ::CreateDirectoryA((dataDir + "\\exports").c_str(), nullptr);
}

void StationApp::loadHistory() {
    std::ifstream in(historyPath);
    std::string line;
    while (std::getline(in, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
        if (!line.empty()) cliHistory.push_back(line);
    }
    while (cliHistory.size() > 50) cliHistory.erase(cliHistory.begin());
}

void StationApp::saveHistory() {
    std::ofstream out(historyPath, std::ios::trunc);
    const std::size_t from = cliHistory.size() > 500 ? cliHistory.size() - 500 : 0;
    for (std::size_t i = from; i < cliHistory.size(); ++i) out << cliHistory[i] << "\n";
}

// 中文时间戳，向导页与历史文件都用这个格式
static std::string cnStamp() {
    SYSTEMTIME st{};
    ::GetLocalTime(&st);
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%04d年%02d月%02d日 %02d:%02d:%02d", st.wYear, st.wMonth,
                  st.wDay, st.wHour, st.wMinute, st.wSecond);
    return std::string(buf);
}

void StationApp::logCliInput(const std::string& command) {
    if (inputLogPath.empty()) return;
    std::ofstream out(inputLogPath, std::ios::app);
    out << cnStamp() << "\t" << command << "\n";
}

void StationApp::logCliTranscript(const std::string& text) {
    if (transcriptPath.empty()) return;
    std::ofstream out(transcriptPath, std::ios::app);
    std::istringstream in(text);
    std::string line;
    bool first = true;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (first) {
            out << "===== " << cnStamp() << " =====\n";
            first = false;
        }
        out << line << "\n";
    }
    out << "\n";
}

void StationApp::appendWizardFile(const std::string& text) {
    std::ofstream out(wizardLogPath, std::ios::app);
    SYSTEMTIME st{};
    ::GetLocalTime(&st);
    char stamp[64];
    std::snprintf(stamp, sizeof(stamp), "%04d-%02d-%02d %02d:%02d:%02d ", st.wYear, st.wMonth,
                  st.wDay, st.wHour, st.wMinute, st.wSecond);
    std::string body = text;
    // 每条前面的两个字符是缩进/符号，时间戳插在行首
    out << stamp << body;
    if (body.empty() || body.back() != '\n') out << "\n";
}

void StationApp::loadConfig() {
    std::ifstream in(configPath);
    if (!in.is_open()) {
        // 首次运行：把老版本放在 exe 同目录的 ini 迁移过来
        char exe[MAX_PATH] = {0};
        GetModuleFileNameA(nullptr, exe, MAX_PATH);
        std::string dir(exe);
        const std::size_t slash = dir.find_last_of("\\/");
        if (slash != std::string::npos) dir.resize(slash + 1);
        std::ifstream old(dir + "espnow_station.ini");
        if (old.is_open()) in.swap(old);
    }
    std::string line;
    while (std::getline(in, line)) {
        const std::size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr(0, eq);
        const std::string v = line.substr(eq + 1);
        if (k == "recv_port") cfgRecvPort = v;
        else if (k == "mac") cfgMac = v;
        else if (k == "key" && !v.empty()) cfgKey = v;
        else if (k == "drone_port") cfgDronePort = v;
    }
}

void StationApp::saveConfig() {
    if (configPath.empty()) return;
    std::ofstream out(configPath, std::ios::trunc);
    out << "recv_port=" << cfgRecvPort << "\n";
    out << "mac=" << cfgMac << "\n";
    out << "key=" << cfgKey << "\n";
    out << "drone_port=" << cfgDronePort << "\n";
}

std::string StationApp::channelName() const {
    if (station.droneSerialOpen()) return "主控直连 " + station.droneSerialName();
    if (station.connected()) return "ESP-NOW";
    return "未连接";
}

void StationApp::openDataDir() {
    ::ShellExecuteW(nullptr, L"open", U8(dataDir).c_str(), nullptr, nullptr, SW_SHOWNORMAL);
}

void StationApp::exportLogs() {
    SYSTEMTIME st{};
    ::GetLocalTime(&st);
    char stamp[32];
    std::snprintf(stamp, sizeof(stamp), "%04d%02d%02d_%02d%02d%02d", st.wYear, st.wMonth, st.wDay,
                  st.wHour, st.wMinute, st.wSecond);
    const std::string dir = dataDir + "\\exports\\export_" + stamp;
    ::CreateDirectoryA(dir.c_str(), nullptr);
    ::CreateDirectoryA((dataDir + "\\exports").c_str(), nullptr);

    // 数据目录里所有「文本类」文件都拷一份（日志、CSV、历史、向导日志、配置）
    int copied = 0;
    WIN32_FIND_DATAA fd{};
    const std::string patterns[2] = {logDir + "\\*.*", dataDir + "\\*.*"};
    for (const std::string& pat : patterns) {
        HANDLE h = ::FindFirstFileA(pat.c_str(), &fd);
        if (h == INVALID_HANDLE_VALUE) continue;
        do {
            if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
            const std::string name = fd.cFileName;
            if (name == "." || name == "..") continue;
            const bool fromLogs = (pat == patterns[0]);
            const std::string src = (fromLogs ? logDir : dataDir) + "\\" + name;
            const std::string dst = dir + (fromLogs ? "\\logs_" : "\\") + name;
            if (::CopyFileA(src.c_str(), dst.c_str(), FALSE)) ++copied;
        } while (::FindNextFileA(h, &fd));
        ::FindClose(h);
    }

    const std::string msg = Format("日志已导出到：%s（%d 个文件）", dir.c_str(), copied);
    setMessage(msg, RGB(30, 120, 60));
    log.line("导出", msg);
    ::ShellExecuteW(nullptr, L"open", U8(dir).c_str(), nullptr, nullptr, SW_SHOWNORMAL);
}

void StationApp::exportTelemetryData() {
    if (teleHistory.empty()) {
        setMessage("还没有遥测数据：先连上无人机，或者用「重放…」导入一份", RGB(190, 30, 30));
        return;
    }
    std::string dir = dataDir + "\\exports";
    ::CreateDirectoryW(U8(dataDir).c_str(), nullptr);
    ::CreateDirectoryW(U8(dir).c_str(), nullptr);
    SYSTEMTIME st{};
    ::GetLocalTime(&st);
    const std::string path =
        Format("%s\\telemetry_%04d%02d%02d_%02d%02d%02d.csv", dir.c_str(), st.wYear, st.wMonth,
               st.wDay, st.wHour, st.wMinute, st.wSecond);
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) {
        setMessage("导出失败：写不了 " + path, RGB(190, 30, 30));
        return;
    }
    out << "\xEF\xBB\xBF";
    out << "time," << el::telemetryCsvHeader() << "\n";
    for (const el::Telemetry& t : teleHistory) {
        out << el::telemetryCsvLine(t) << "\n";
    }
    out.close();
    lastExportPath = path;
    setMessage(Format("已导出 %d 条遥测：%s", (int)teleHistory.size(), path.c_str()),
               RGB(20, 120, 60));
    log.line("导出", "遥测 " + path);
    if (selfTestStep < 0) {   // 自检时别弹资源管理器
        ::ShellExecuteW(nullptr, L"open", U8(dir).c_str(), nullptr, nullptr, SW_SHOWNORMAL);
    }
}

// 把 CSV 的一行还原成 Telemetry（列顺序与 telemetryCsvLine 一致，首列可能是时间）
static bool parseTelemetryCsvLine(const std::string& line, el::Telemetry* out) {
    std::vector<std::string> f;
    std::string tok;
    for (char c : line) {
        if (c == ',') {
            f.push_back(tok);
            tok.clear();
        } else if (c != '\r') {
            tok.push_back(c);
        }
    }
    f.push_back(tok);
    if (f.size() < 24) return false;
    std::size_t i = 0;
    // 第一列不是数字（时间戳）就跳过
    auto isNum = [](const std::string& s) {
        for (char c : s) {
            if (!(c == '-' || c == '+' || c == '.' || (c >= '0' && c <= '9'))) return false;
        }
        return !s.empty();
    };
    if (!isNum(f[0])) i = 1;
    if (f.size() < i + 23) return false;
    auto fl = [&](std::size_t k) { return (float)std::atof(f[i + k].c_str()); };
    auto ui = [&](std::size_t k) { return (unsigned)std::strtoul(f[i + k].c_str(), nullptr, 0); };
    out->roll = fl(0);
    out->pitch = fl(1);
    out->yaw = fl(2);
    out->gx = fl(3);
    out->gy = fl(4);
    out->gz = fl(5);
    out->batV = fl(6);
    out->altM = fl(7);
    out->baroAltM = fl(8);
    out->tofM = fl(9);
    out->magHeading = fl(10);
    out->flowVx = fl(11);
    out->flowVy = fl(12);
    out->throttle = (uint16_t)ui(13);
    out->motor[0] = (uint16_t)ui(14);
    out->motor[1] = (uint16_t)ui(15);
    out->motor[2] = (uint16_t)ui(16);
    out->motor[3] = (uint16_t)ui(17);
    out->flags = (uint16_t)ui(18);
    out->failsafe = (uint8_t)ui(19);
    out->loopUs = (uint16_t)ui(20);
    out->uptimeS = ui(21);
    out->heapFreeKb = (uint16_t)ui(22);
    out->imuAgeMs = (uint16_t)ui(23);
    return true;
}

void StationApp::startReplay() {
    if (replayRunning) {
        stopReplay();
        setMessage("已停止重放", RGB(80, 86, 98));
        return;
    }
    wchar_t file[MAX_PATH] = L"";
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = hwnd;
    ofn.lpstrFilter = L"遥测 CSV (*.csv)\0*.csv\0所有文件 (*.*)\0*.*\0";
    ofn.lpstrFile = file;
    ofn.nMaxFile = MAX_PATH;
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
    if (!::GetOpenFileNameW(&ofn)) return;

    std::ifstream in(file);
    if (!in) {
        setMessage("重放：打不开这个文件", RGB(190, 30, 30));
        return;
    }
    std::vector<el::Telemetry> frames;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        el::Telemetry t{};
        if (parseTelemetryCsvLine(line, &t)) frames.push_back(t);
    }
    if (frames.empty()) {
        setMessage("重放：这个 CSV 里没有能识别的遥测行（要用本程序导出的文件）",
                   RGB(190, 30, 30));
        return;
    }

    replayFrames.swap(frames);
    replayIndex = 0;
    replayStop.store(false);
    replayPaused = false;
    replayRunning = true;
    histRoll.clear();
    histPitch.clear();
    histYaw.clear();
    if (replayThread.joinable()) replayThread.join();
    replayThread = std::thread([this]() {
        while (!replayStop.load() && replayIndex < replayFrames.size()) {
            if (!replayPaused) {
                std::unique_ptr<TelemetryBox> box(new TelemetryBox());
                box->ok = true;
                box->tele = replayFrames[replayIndex];
                ++replayIndex;
                ::PostMessageW(hwnd, kMsgTelemetry, 0, (LPARAM)box.release());
            }
            int ms = 100 / (replaySpeed < 1 ? 1 : replaySpeed);
            if (replayHalf) ms *= 2;
            std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        }
        replayRunning = false;
    });
    setMessage(Format("开始重放：%d 帧（来自 %ls）", (int)replayFrames.size(), file),
               RGB(20, 120, 60));
    log.line("重放", Format("导入 %d 帧", (int)replayFrames.size()));
}

void StationApp::stopReplay() {
    replayStop.store(true);
    if (replayThread.joinable()) replayThread.join();
    replayRunning = false;
    replayPaused = false;
    replayFrames.clear();
    replayIndex = 0;
}

void StationApp::toggleReplayPause() {
    if (!replayRunning) {
        setMessage("现在没有在重放：先点「重放…」导入一份 CSV", RGB(80, 86, 98));
        return;
    }
    replayPaused = !replayPaused;
    SetWindowTextW(GetDlgItem(hwnd, kIdBtnReplayPause), replayPaused ? L"继续" : L"暂停");
    setMessage(replayPaused ? "重放已暂停" : "继续重放", RGB(80, 86, 98));
}

void StationApp::cycleReplaySpeed() {
    // 轮转：0.5x → 1x → 2x → 4x → 0.5x
    if (replayHalf) {
        replayHalf = false;
        replaySpeed = 1;
    } else if (replaySpeed == 1) {
        replaySpeed = 2;
    } else if (replaySpeed == 2) {
        replaySpeed = 4;
    } else {
        replaySpeed = 1;
        replayHalf = true;
    }
    const wchar_t* label = replayHalf ? L"0.5x"
                                      : (replaySpeed == 1 ? L"1x" : (replaySpeed == 2 ? L"2x" : L"4x"));
    SetWindowTextW(GetDlgItem(hwnd, kIdBtnReplaySpeed), label);
}

std::string StationApp::replayStatus() const {
    if (!replayRunning) return std::string();
    const int pct = replayFrames.empty()
                        ? 0
                        : (int)(replayIndex * 100 / replayFrames.size());
    const char* sp = replayHalf ? "0.5x" : (replaySpeed == 1 ? "1x" : (replaySpeed == 2 ? "2x" : "4x"));
    return Format("重放 %d%% (%d/%d) %s%s", pct, (int)replayIndex, (int)replayFrames.size(), sp,
                  replayPaused ? " 已暂停" : "");
}

void StationApp::appendWizardLog(const std::string& text) {
    // 每条「事件」前面加中文时间；缩进两格的是上一条的细说，不再重复时间。
    std::string stamped = text;
    if (!text.empty() && text.compare(0, 2, "  ") != 0) {
        stamped = "[" + cnStamp() + "] " + text;
    }
    std::string cur;
    if (editWizardLog) {
        const int len = GetWindowTextLengthW(editWizardLog);
        std::wstring w((std::size_t)len + 1, L'\0');
        GetWindowTextW(editWizardLog, &w[0], len + 1);
        cur = std::string(w.begin(), w.begin() + len);  // 仅为拼接用，不做编码转换
    }
    (void)cur;
    const std::wstring w = U8(stamped);
    const int pos = GetWindowTextLengthW(editWizardLog);
    SendMessageW(editWizardLog, EM_SETSEL, pos, pos);
    SendMessageW(editWizardLog, EM_REPLACESEL, FALSE, (LPARAM)w.c_str());
}

void StationApp::appendCliOutput(const std::string& text) {
    const std::wstring w = U8(text);
    const int pos = GetWindowTextLengthW(editCliOut);
    SendMessageW(editCliOut, EM_SETSEL, pos, pos);
    SendMessageW(editCliOut, EM_REPLACESEL, FALSE, (LPARAM)w.c_str());
}

// 读窗口文本（UTF-8）
static std::string ReadWideText(HWND h) {
    if (!h) return std::string();
    const int len = GetWindowTextLengthW(h);
    if (len <= 0) return std::string();
    std::wstring w((std::size_t)len + 1, L'\0');
    GetWindowTextW(h, &w[0], len + 1);
    const int need = ::WideCharToMultiByte(CP_UTF8, 0, w.c_str(), len, nullptr, 0, nullptr, nullptr);
    std::string out((std::size_t)(need > 0 ? need : 0), '\0');
    if (need > 0) ::WideCharToMultiByte(CP_UTF8, 0, w.c_str(), len, &out[0], need, nullptr, nullptr);
    return out;
}

// 通过主控串口改无人机密钥（本地 CLI）
static bool syncDroneKey(const std::string& port, const std::string& key, std::string* detail) {
    el::SerialTransport serial;
    std::string err;
    if (!serial.open(port, 115200, &err)) {
        if (detail) *detail = "打开主控串口失败：" + err;
        return false;
    }
    const std::string cmd = "key " + key + "\r\n";
    serial.write(reinterpret_cast<const uint8_t*>(cmd.data()), cmd.size());
    char buf[512];
    std::string got;
    for (int i = 0; i < 40 && got.find("密钥已更新") == std::string::npos; ++i) {
        const int n = serial.read(reinterpret_cast<uint8_t*>(buf), sizeof(buf), 50);
        if (n > 0) got.append(buf, (std::size_t)n);
    }
    serial.close();
    if (detail) *detail = got.empty() ? "主控串口没有回应" : got;
    return got.find("密钥已更新") != std::string::npos;
}

// 「扫描端口」的后台探测：对每个口发 espnow，能读到「本机 MAC」的就是主控；
// 能读到 [bridge] 横幅、或者既不是主控又排在后面的，就是 S3 接收机。
void StationApp::autoDetectPorts(std::vector<std::string> ports) {
    std::string dronePort, recvPort, mac;
    std::vector<std::string> others;

    for (const std::string& p : ports) {
        el::SerialTransport t;
        std::string err;
        if (!t.open(p, 115200, &err)) continue;
        uint8_t buf[256];
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));  // 开串口会复位板子，等它启动
        for (int i = 0; i < 6; ++i) t.read(buf, sizeof(buf), 20);
        const char junk[] = "espnow\r\n";
        t.write(reinterpret_cast<const uint8_t*>(junk), sizeof(junk) - 1);
        std::string text;
        int idle = 0;
        for (int waited = 0; waited < 1200; waited += 20) {
            const int n = t.read(buf, sizeof(buf), 20);
            if (n > 0) {
                text.append(reinterpret_cast<const char*>(buf), (std::size_t)n);
                idle = 0;
            } else {
                idle += 20;
                if (!text.empty() && idle >= 160) break;
            }
        }
        t.close();

        const std::size_t macPos = text.find("本机 MAC");
        if (macPos != std::string::npos) {
            dronePort = p;
            std::string got;
            for (std::size_t i = macPos + 4; i < text.size() && got.size() < 17; ++i) {
                const char c = text[i];
                if (std::isxdigit((unsigned char)c) || c == ':') {
                    got.push_back(c);
                } else if (!got.empty()) {
                    break;
                }
            }
            if (got.size() == 17) mac = got;
        } else if (text.find("[bridge]") != std::string::npos) {
            recvPort = p;
        } else {
            others.push_back(p);
        }
    }

    if (recvPort.empty()) {
        for (const std::string& p : others) {
            if (p != dronePort) { recvPort = p; break; }
        }
    }

    {
        std::lock_guard<std::mutex> lock(stationMutex);
        detectedDrone = dronePort;
        detectedRecv = recvPort;
        detectedMac = mac;
    }
    if (hwnd != nullptr) PostMessageW(hwnd, kMsgDetect, 0, 0);
}

void StationApp::runWizard() {
    if (bgBusy.exchange(true)) return;
    const std::string recvPort = ReadWideText(cmbRecvPort);
    const std::string mac = ReadWideText(editMac);
    const std::string key = ReadWideText(editKey);
    const std::string dronePort = ReadWideText(cmbDronePort);
    const bool diag = diagOnly;

    auto post = [this](const std::string& text) {
        ::PostMessageW(hwnd, kMsgWizard, 0, (LPARAM)new std::string(text));
        appendWizardFile(text);
    };

    post("──── 连接向导 ────\r\n");
    if (diag) post("（只做诊断：不配对、不改密钥）\r\n");

    if (recvPort.empty()) {
        post("✗ 没有填接收机串口（ESP32-S3 桥接那个口）\r\n");
        bgBusy.store(false);
        return;
    }
    if (!diag && (key.size() < 8 || key.size() > 16)) {
        post("✗ 密钥长度必须是 8..16 字节（无人机端按 16 字节定长存放）\r\n");
        bgBusy.store(false);
        return;
    }

    std::string detail;
    // 1) 主控 USB（可选）：先确认线通、CLI 有回应，再决定要不要改密钥
    bool droneOk = false;
    if (!dronePort.empty()) {
        post("① 主控串口 " + dronePort + "：握手……\r\n");
        {
            std::lock_guard<std::mutex> lock(stationMutex);
            station.closeDroneSerial();
            std::string err;
            if (station.openDroneSerial(dronePort, 115200, &err)) {
                std::string out;
                std::string cerr;
                if (station.cliLocal("ver", &out, &cerr)) {
                    droneOk = true;
                    post("   ✓ 主控在线，版本信息：\r\n" + out);
                } else {
                    post("   ✗ 打开成功但命令没回应：" + cerr + "\r\n");
                    post("     常见原因：① 这个口其实是接收机（S3 桥接），主控要选另一个 COM"
                         "（插拔一次看哪个消失）② 串口被网页/串口助手占用 ③ 主控还是旧固件\r\n");
                    station.closeDroneSerial();
                }
            } else {
                post("   ✗ 打开主控串口失败：" + err + "\r\n");
            }
        }
        if (droneOk && !diag) {
            post("   正在写入链路密钥……\r\n");
            std::string out, cerr;
            bool ok = false;
            {
                std::lock_guard<std::mutex> lock(stationMutex);
                ok = station.cliLocal("key " + key, &out, &cerr);
            }
            if (ok && out.find("密钥已更新") != std::string::npos) {
                post("   ✓ 密钥已写入无人机 NVS\r\n");
            } else {
                post("   ⚠ 写密钥可能失败：" + (ok ? out : cerr) + "\r\n");
                post("     如果提示「未知命令」，说明主控固件还是旧版，需要重烧 app 分区\r\n");
            }
        }
    }

    // 2) 打开接收机串口 + 设密钥
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        station.codec().setKey(reinterpret_cast<const uint8_t*>(key.data()), key.size());
        std::string err;
        if (!station.openSerial(recvPort, 115200, &err)) {
            post("✗ 打开接收机串口失败：" + err + "\r\n");
            bgBusy.store(false);
            return;
        }
    }
    post("② 已打开 " + recvPort + "（S3 桥接），先 PING 无人机……\r\n");

    // 2.1) PING：这一步把「S3 通了」和「无人机没回」分开，失败时提示才有意义
    {
        bool pong = false;
        std::string lastErr;
        for (int i = 0; i < 3 && !pong; ++i) {
            std::lock_guard<std::mutex> lock(stationMutex);
            const el::Link::Reply r = station.request(el::kReqPing);
            if (r.ok) {
                pong = true;
            } else {
                lastErr = r.error;
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
        }
        if (!pong) {
            post("✗ PING 没有回执（" + (lastErr.empty() ? "超时" : lastErr) + "）\r\n");
            post("  S3 桥接本身是透明转发，回执必须由无人机主控发出。逐项排查：\r\n");
            post("  1) 主控是否在跑带 ESP-NOW 端点的固件？（串口敲 espnow 看是否有配对信息）\r\n");
            post("  2) 主控和 S3 是否同一信道？无人机 AP 默认信道 1，S3 也是 1\r\n");
            post("  3) 两端密钥是否一致？密钥不同会让校验/签名全失败（表现为没回执）\r\n");
            post("  4) S3 是否已经学到主控 MAC？按住 S3 的 GPIO0 上电 3 秒可清空重学\r\n");
            post("  5) 无人机是否已配对？未配对时读类请求仍应回，只有写类会被拒\r\n");
            bgBusy.store(false);
            return;
        }
        post("   ✓ 收到 PONG，链路是通的\r\n");
    }
    if (diag) {
        post("③ 读一次无人机自述……\r\n");
        std::string out, err;
        {
            std::lock_guard<std::mutex> lock(stationMutex);
            if (station.cliExec("espnow", &out, &err)) {
                post(out);
                if (!mac.empty() && out.find(mac) == std::string::npos) {
                    post("⚠ 这个 MAC 和你在向导里填的不一致，确认连的是不是目标飞机\r\n");
                }
            } else {
                post("⚠ 读自述失败：" + err + "\r\n");
            }
        }
        post("诊断结束（没有改任何设置）\r\n");
        bgBusy.store(false);
        return;
    }

    // 3) 配对：取挑战 → 回挑战+HMAC → 查状态
    std::string challenge;
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        station.setTimeoutMs(800);   // 配对走 250 字节，给宽一点
        const el::Link::Reply r = station.request(el::kReqPairStart);
        if (!r.ok || r.body.size() < 8) {
            post("✗ 取配对挑战失败：" +
                 (r.error.empty() ? (r.body.empty() ? "回执为空" : "挑战长度不对") : r.error) + "\r\n");
            post("  说明链路通了但配对请求没被接受：检查无人机是否已与别的接收机配对"
                 "（先串口敲 espnow 看对端 MAC），必要时在无人机串口执行 pair reset\r\n");
            bgBusy.store(false);
            return;
        }
        challenge.assign(reinterpret_cast<const char*>(r.body.data()), 8);
    }
    post("   已取到挑战（8 字节）\r\n");

    {
        std::lock_guard<std::mutex> lock(stationMutex);
        std::vector<uint8_t> body(challenge.begin(), challenge.end());
        const el::Digest proof = station.codec().hmac(challenge.data(), challenge.size());
        body.insert(body.end(), proof.begin(), proof.begin() + 8);
        const el::Link::Reply r = station.request(el::kReqPairConfirm, body);
        if (!r.ok) {
            post("✗ 配对确认失败：" + (r.error.empty() ? "被拒绝" : r.error) + "\r\n");
            bgBusy.store(false);
            return;
        }
    }
    post("   ✓ 配对确认已接受\r\n");

    {
        std::lock_guard<std::mutex> lock(stationMutex);
        station.setTimeoutMs(300);
        const el::Link::Reply r = station.request(el::kReqPairStatus);
        const bool paired = r.ok && r.body.size() >= 1 && r.body[0] != 0;
        post(paired ? "✓ 已配对\r\n" : "✗ 无人机报告仍未配对\r\n");
    }

    // 4) 远程 CLI 读一次 espnow，核对 MAC 与密钥指纹
    {
        std::string out, err;
        std::lock_guard<std::mutex> lock(stationMutex);
        if (station.cliExec("espnow", &out, &err)) {
            post("③ 无人机侧自述：\r\n" + out);
            if (!mac.empty() && out.find(mac) == std::string::npos) {
                post("⚠ 这个 MAC 和你在向导里填的不一致，确认连的是不是目标飞机\r\n");
            }
        } else {
            post("⚠ 远程 CLI 读取失败：" + err + "\r\n");
        }
    }

    // 5) 保存配置
    cfgRecvPort = recvPort;
    cfgMac = mac;
    cfgKey = key;
    cfgDronePort = dronePort;
    saveConfig();
    post("✓ 配置已保存到 " + configPath + "\r\n");
    post(droneOk ? "主控串口保持打开：命令行页会优先走本地 USB（更稳、不占射频）\r\n"
                 : "命令行页走 ESP-NOW\r\n");
    bgBusy.store(false);
}

void StationApp::sendCliCommand() {
    std::string command = ReadWideText(editCliIn);
    if (command.empty()) return;
    SetWindowTextW(editCliIn, L"");
    cliPending = command;
    sendCliCommand(cliPending, true);
}

void StationApp::runCliCommand(const std::string& command) {
    if (command.empty()) return;
    cliPending = command;
    if (bgThread.joinable()) bgThread.join();
    bgThread = std::thread([this] { sendCliCommand(cliPending, true); });
}

void StationApp::sendCliCommand(const std::string& command, bool echo) {
    if (bgBusy.exchange(true)) return;

    // 本地优先：主控 USB 插着就直接读它的串口 CLI，比空中链路稳，也不占射频。
    // 只有本地口没开（或写失败）才回落到 ESP-NOW 的 0x40。
    bool local = false;
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        local = station.droneSerialOpen();
    }
    const std::string channel = local ? ("主控直连 " + station.droneSerialName()) : "ESP-NOW";
    if (echo) {
        ::PostMessageW(hwnd, kMsgCli, 0,
                       (LPARAM)new std::string("> " + command + "    [" + channel + "]\r\n"));
    }

    std::string out, err;
    bool ok = false;
    if (local) {
        std::lock_guard<std::mutex> lock(stationMutex);
        ok = station.cliLocal(command, &out, &err);
        if (!ok) {
            // 线被拔了/口换了：Windows 上句柄可能还「开着」，靠 PortPresent 兜不住时这里兜一次
            station.closeDroneSerial();
            ::PostMessageW(hwnd, kMsgPortGone, 0, 0);
        }
        if (!ok && station.connected()) {
            out.clear();
            err.clear();
            ok = station.cliExec(command, &out, &err);   // 本地口没回应就回落空中链路
        }
    } else {
        std::lock_guard<std::mutex> lock(stationMutex);
        ok = station.cliExec(command, &out, &err);
    }

    std::string text = ok ? out : ("✗ " + err + "\r\n");
    if (!text.empty() && text.back() != '\n') text += "\r\n";
    log.line("命令", command + "  [" + channel + "]" + (ok ? "  → 成功" : "  → 失败：" + err));

    if (cliHistory.empty() || cliHistory.back() != command) {
        cliHistory.push_back(command);
        if (cliHistory.size() > 50) cliHistory.erase(cliHistory.begin());
    }
    cliHistoryPos = -1;
    saveHistory();           // ↑↓ 用的精简历史，下次启动还能翻到
    logCliInput(command);    // 文件一：只有输入的命令
    logCliTranscript("> " + command + "    [" + channel + "]\r\n" + text);  // 文件二：命令 + 输出

    ::PostMessageW(hwnd, kMsgCli, 0, (LPARAM)new std::string(text));
    bgBusy.store(false);
}

void StationApp::startWorker() {
    running.store(true);
    worker = std::thread(&StationApp::workerLoop, this);
}

void StationApp::stopWorker() {
    running.store(false);
    if (worker.joinable()) worker.join();
}

void StationApp::workerLoop() {
    while (running.load()) {
        TelemetryBox* box = new TelemetryBox();
        {
            std::lock_guard<std::mutex> lock(stationMutex);
            if (!station.connected()) {
                // 没连任何链路时不去发请求（否则每 100ms 报一次「等待回执超时」）
                box->ok = false;
                box->error = "未连接";
                box->idle = true;
            } else {
                std::string err;
                box->ok = station.fetchTelemetry(&box->tele, &err);
                box->error = err;
            }
        }
        if (!::PostMessageW(hwnd, kMsgTelemetry, 0, (LPARAM)box)) delete box;

        // 每秒看一次主控串口还在不在：USB 拔掉后 Windows 会把这个口从列表里删掉
        if (++portTick >= 10) {
            portTick = 0;
            bool gone = false;
            {
                std::lock_guard<std::mutex> lock(stationMutex);
                if (station.droneSerialOpen() && !station.dronePortPresent()) {
                    station.closeDroneSerial();
                    gone = true;
                }
            }
            if (gone) ::PostMessageW(hwnd, kMsgPortGone, 0, 0);
        }
        ::Sleep(100);
    }
}

void StationApp::applyTelemetry(const TelemetryBox& box) {
    if (box.idle) {
        haveTele = false;
        failStreak = 0;
        linkText = "链路：未连接";
        return;
    }
    if (!box.ok) {
        ++failStreak;
        if (failStreak == 1 || failStreak % 20 == 0) {
            setMessage("取遥测失败：" + box.error, RGB(190, 30, 30));
            log.line("错误", "取遥测失败：" + box.error);
        }
        linkText = "链路：无回执";
        return;
    }
    failStreak = 0;
    haveTele = true;
    tele = box.tele;
    teleHistory.push_back(tele);
    while (teleHistory.size() > 18000) teleHistory.pop_front();  // 约 30 分钟 @10Hz

    histRoll.push_back(tele.roll);
    histPitch.push_back(tele.pitch);
    histYaw.push_back(tele.yaw);
    if ((int)histRoll.size() > kHistory) {
        histRoll.pop_front();
        histPitch.pop_front();
        histYaw.pop_front();
    }

    el::Link::Stats st;
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        st = station.stats();
    }
    const std::string rp = replayStatus();
    linkText = Format("%s   收发 %llu/%llu   重发 %llu   超时 %llu   坏帧 %llu",
                      station.simulated() ? "内置模拟" : station.linkName().c_str(),
                      (unsigned long long)st.tx, (unsigned long long)st.rx,
                      (unsigned long long)st.retries, (unsigned long long)st.timeouts,
                      (unsigned long long)st.badFrames) +
               (rp.empty() ? std::string() : ("   " + rp));

    // 日志：1 秒一条遥测，方便事后画曲线
    if (++logTicks >= 10 && !replayRunning) {   // 重放的数据不再写进今天的日志
        logTicks = 0;
        log.telemetry(el::telemetryCsvLine(tele));
    }
    InvalidateRect(hwnd, nullptr, FALSE);
}

void StationApp::populateList() {
    ListView_DeleteAllItems(listParams);
    for (std::size_t i = 0; i < params.size(); ++i) {
        const el::ParamInfo* info = el::findParamById(params[i].first);
        const std::string idText =
            info ? Format("0x%04X", info->id) : Format("0x%04X", params[i].first);
        const std::string name = info ? info->name : "?";
        const std::string label = info ? info->label : "未知参数";
        const std::string unit = info ? info->unit : "";
        const std::string value = info ? el::formatParamNumber(*info, params[i].second) : "-";
        const std::string def = info ? el::formatParamNumber(*info, info->defaultValue) : "-";
        const std::string range = info ? Format("%.3g ~ %.3g", info->minValue, info->maxValue) : "-";

        std::wstring idWide = U8(idText);
        LVITEMW item{};
        item.mask = LVIF_TEXT;
        item.iItem = (int)i;
        item.pszText = const_cast<wchar_t*>(idWide.c_str());
        const int row = ListView_InsertItem(listParams, &item);
        const std::wstring cells[6] = {U8(name), U8(label), U8(value), U8(unit), U8(def), U8(range)};
        for (int c = 0; c < 6; ++c) {
            ListView_SetItemText(listParams, row, c + 1, const_cast<wchar_t*>(cells[c].c_str()));
        }
    }
    if (!params.empty() && selectedRow < 0) {
        selectedRow = 0;
        ListView_SetItemState(listParams, 0, LVIS_SELECTED | LVIS_FOCUSED, LVIS_SELECTED | LVIS_FOCUSED);
        const el::ParamInfo* info = el::findParamById(params[0].first);
        if (info) SetWindowTextW(editValue, U8(el::formatParamNumber(*info, params[0].second)).c_str());
    }
}

void StationApp::refreshParams() {
    std::vector<std::pair<uint16_t, float>> list;
    std::string err;
    bool ok = false;
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        if (!station.connected()) {
            setMessage("还没连上：先到「① 连接向导」配置并连接", RGB(80, 86, 98));
            return;
        }
        ok = station.fetchParams(&list, &err);
    }
    if (!ok) {
        setMessage("刷新参数失败：" + err, RGB(190, 30, 30));
        log.line("错误", "刷新参数失败：" + err);
        return;
    }
    params = list;
    selectedRow = -1;
    populateList();
    setMessage(Format("参数已刷新：%zu 项（链路只传变量，中文与范围由本地补全）", params.size()),
               RGB(30, 110, 60));
    log.line("参数", Format("刷新 %zu 项", params.size()));
}

void StationApp::applyParamWrite() {
    if (selectedRow < 0 || selectedRow >= (int)params.size()) {
        setMessage("先在列表里选一个参数", RGB(190, 30, 30));
        return;
    }
    wchar_t buf[64] = {0};
    GetWindowTextW(editValue, buf, 63);
    wchar_t* end = nullptr;
    const double value = wcstod(buf, &end);
    if (end == buf) {
        setMessage("输入的不是数字", RGB(190, 30, 30));
        return;
    }
    const uint16_t id = params[selectedRow].first;
    const el::ParamInfo* info = el::findParamById(id);
    if (!info) {
        setMessage("本地参数表里没有这个 ID，拒绝写入", RGB(190, 30, 30));
        return;
    }
    if (!el::paramValueInRange(*info, (float)value)) {
        setMessage(Format("%s 允许范围 %.4g ~ %.4g，%g 超出范围", info->name, info->minValue,
                          info->maxValue, value),
                   RGB(190, 30, 30));
        return;
    }
    std::string err;
    bool ok = false;
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        ok = station.writeParam(id, (float)value, &err);
    }
    if (!ok) {
        setMessage(Format("写入 %s 失败：%s", info->name, err.c_str()), RGB(190, 30, 30));
        log.line("错误", Format("写入 %s=%g 失败：%s", info->name, value, err.c_str()));
        return;
    }
    params[selectedRow].second = (float)value;
    // 刷新该行
    const std::string valueText = el::formatParamNumber(*info, (float)value);
    ListView_SetItemText(listParams, selectedRow, 3,
                         const_cast<wchar_t*>(U8(valueText).c_str()));
    setMessage(Format("已写入 %s = %s（点「保存到 NVS」才会掉电保持）", info->name,
                      valueText.c_str()),
               RGB(30, 110, 60));
    log.line("参数", Format("写入 %s=%g 成功", info->name, value));
}

void StationApp::openSerial() {
    wchar_t buf[64] = {0};
    GetWindowTextW(cmbPort, buf, 63);
    std::string port;
    for (int i = 0; buf[i] != 0; ++i) port.push_back((char)buf[i]);
    if (port.empty()) {
        setMessage("下拉框里没有串口，插好 ESP32-S3 桥接板后点「启动模拟」旁边的下拉刷新",
                   RGB(190, 30, 30));
        return;
    }
    std::string err;
    bool ok = false;
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        ok = station.openSerial(port, 115200, &err);
    }
    if (!ok) {
        setMessage("打开 " + port + " 失败：" + err, RGB(190, 30, 30));
        log.line("错误", "打开串口失败：" + err);
        return;
    }
    setMessage("已打开 " + port + " @115200，开始等待遥测", RGB(30, 110, 60));
    log.line("链路", "打开串口 " + port);
    std::lock_guard<std::mutex> lock(stationMutex);
    (void)lock;
    refreshParams();
}

// ---------------------------------------------------------------- 自检
// 隐藏窗口下按 120ms 一步驱动真实控件（ListView / 编辑框 / 写入按钮的处理函数），
// 结果写到 gui_selftest.txt，退出码 0=全过、2=有失败。用法：espnow_gui.exe --selftest
void StationApp::selfTestCheck(bool ok, const std::string& what) {
    selfTestReport += std::string(ok ? "[通过] " : "[失败] ") + what + "\n";
    if (!ok) ++selfTestFails;
}

void StationApp::beginSelfTest() {
    selfTestStep = 0;
    selfTestFails = 0;
    selfTestReport.clear();
    // 自检走内置模拟（真机不在 CI 里）；正常启动不再自动进模拟
    {
        std::lock_guard<std::mutex> lock(stationMutex);
        std::string err;
        if (!station.startSim(&err) && !station.simulated()) {
            selfTestCheck(false, "启动内置模拟：" + err);
        }
    }
    // 自检从空表开始：链路刚建好时第一帧可能要等几十毫秒，多试几次
    for (int i = 0; i < 20 && params.size() != 22; ++i) {
        refreshParams();
        if (params.size() == 22) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    SetTimer(hwnd, 1, 120, nullptr);
}

void StationApp::stepSelfTest() {
    auto indexOf = [this](uint16_t id) {
        for (std::size_t i = 0; i < params.size(); ++i)
            if (params[i].first == id) return (int)i;
        return -1;
    };

    switch (selfTestStep) {
        case 0: {
            selfTestCheck(params.size() == 22, Format("参数表拉到 %zu 项（期望 22）", params.size()));
            el::Telemetry t;
            std::string err;
            bool ok = false;
            {
                std::lock_guard<std::mutex> lock(stationMutex);
                ok = station.fetchTelemetry(&t, &err);
            }
            selfTestCheck(ok, ok ? std::string("遥测帧解码成功") : "遥测失败：" + err);
            if (ok) {
                selfTestCheck(t.loopUs > 0 && t.loopUs < 5000,
                              Format("控制周期 %u us 在合理范围", (unsigned)t.loopUs));
                selfTestCheck(t.batV > 2.0f && t.batV < 5.0f, Format("电池电压 %.2f V 合理", t.batV));
            }
            break;
        }
        case 1: {
            const int idx = indexOf(0x0105);
            selfTestCheck(idx >= 0, "在表里找到 telem_period_ms(0x0105)");
            if (idx >= 0) {
                ListView_SetItemState(listParams, idx, LVIS_SELECTED | LVIS_FOCUSED,
                                      LVIS_SELECTED | LVIS_FOCUSED);
                selfTestCheck(selectedRow == idx,
                              Format("点选第 %d 行后 selectedRow=%d", idx, selectedRow));
                wchar_t buf[64] = {0};
                GetWindowTextW(editValue, buf, 63);
                selfTestCheck(std::wstring(buf) == L"50", "编辑框自动回填默认值 50");
            }
            break;
        }
        case 2: {
            SetWindowTextW(editValue, L"120");
            applyParamWrite();
            const int idx = indexOf(0x0105);
            selfTestCheck(idx >= 0 && std::fabs(params[idx].second - 120.0f) < 1e-3f,
                          "写入 120 后本地缓存已更新");
            wchar_t cell[64] = {0};
            if (idx >= 0) ListView_GetItemText(listParams, idx, 3, cell, 63);
            selfTestCheck(std::wstring(cell) == L"120", "表格「当前值」列同步刷新为 120");
            selfTestCheck(message.find("已写入") == 0, "状态栏提示：" + message);
            break;
        }
        case 3: {
            std::vector<std::pair<uint16_t, float>> fresh;
            std::string err;
            bool ok = false;
            {
                std::lock_guard<std::mutex> lock(stationMutex);
                ok = station.fetchParams(&fresh, &err);
            }
            float value = -1.0f;
            for (const auto& item : fresh)
                if (item.first == 0x0105) value = item.second;
            selfTestCheck(ok, ok ? std::string("重新拉表成功") : "重新拉表失败：" + err);
            selfTestCheck(std::fabs(value - 120.0f) < 1e-3f,
                          Format("无人机侧回读 telem_period_ms = %.0f（期望 120）", value));
            break;
        }
        case 4: {
            std::string err;
            bool ok = false;
            {
                std::lock_guard<std::mutex> lock(stationMutex);
                ok = station.saveParams(&err);
            }
            selfTestCheck(ok, ok ? std::string("保存到 NVS 成功") : "保存到 NVS 失败：" + err);
            break;
        }
        case 5: {
            SetWindowTextW(editValue, L"5000");
            applyParamWrite();
            selfTestCheck(message.find("超出范围") != std::string::npos,
                          "5000 超出 10~1000 被本地拦下：" + message);
            const int idx = indexOf(0x0105);
            selfTestCheck(idx >= 0 && std::fabs(params[idx].second - 120.0f) < 1e-3f,
                          "被拒后参数仍是 120（没有把坏值写进去）");
            break;
        }
        case 6: {
            SetWindowTextW(editValue, L"abc");
            applyParamWrite();
            selfTestCheck(message == "输入的不是数字", "非数字输入被拒：" + message);
            break;
        }
        case 7: {
            // 远程 CLI：短命令走原文回执
            std::string out, err;
            bool ok = false;
            {
                std::lock_guard<std::mutex> lock(stationMutex);
                ok = station.cliExec("ver", &out, &err);
            }
            selfTestCheck(ok, ok ? std::string("远程 CLI 短命令执行成功") : "远程 CLI 失败：" + err);
            if (ok) selfTestCheck(out.find("模拟器") != std::string::npos,
                                  "短命令回执长度 " + std::to_string(out.size()) + " 字节");
            break;
        }
        case 8: {
            // 远程 CLI：长命令（模拟 st 约 1 KB）必须靠 0x41 分片收齐
            std::string out, err;
            bool ok = false;
            {
                std::lock_guard<std::mutex> lock(stationMutex);
                ok = station.cliExec("st", &out, &err);
            }
            selfTestCheck(ok, ok ? std::string("远程 CLI 长命令执行成功") : "远程 CLI 分片失败：" + err);
            selfTestCheck(out.size() > 600,
                          "长输出拼装 " + std::to_string(out.size()) + " 字节（期望 > 600）");
            selfTestCheck(out.find("解锁状态") != std::string::npos, "长输出内容完整（含首行）");
            break;
        }
        case 9: {
            setPage(kPagePanel);
            // 自检窗口本身没有 ShowWindow，所以看控件自己的 WS_VISIBLE 位，而不是 IsWindowVisible
            auto shown = [](HWND h) { return h && (GetWindowLongW(h, GWL_STYLE) & WS_VISIBLE) != 0; };
            const bool panelOn = shown(listParams);
            const bool wizOff = !shown(editWizardLog);
            const bool cliOff = !shown(editCliOut);
            selfTestCheck(panelOn && wizOff && cliOff, "切到仪表页：面板可见、向导与命令行隐藏");
            selfTestCheck(TabCtrl_GetCurSel(tab) == kPagePanel, "页签选中态同步到「仪表」");
            break;
        }
        case 10: {
            setPage(kPageCli);
            auto shown = [](HWND h) { return h && (GetWindowLongW(h, GWL_STYLE) & WS_VISIBLE) != 0; };
            const bool cliOn = shown(editCliOut);
            const bool panelOff = !shown(listParams);
            selfTestCheck(cliOn && panelOff, "切到命令行页：命令行可见、仪表隐藏");
            selfTestCheck(TabCtrl_GetCurSel(tab) == kPageCli, "页签选中态同步到「命令行」");
            {
                // 导出/重放的底层：CSV 行 ↔ Telemetry 往返
                el::Telemetry a = tele;  // 最近一帧（自检里是模拟器的数据）
                const std::string line = el::telemetryCsvLine(a);
                el::Telemetry b{};
                const bool parsed = parseTelemetryCsvLine(line, &b);
                selfTestCheck(parsed && std::fabs(a.roll - b.roll) < 0.01f &&
                                  std::fabs(a.batV - b.batV) < 0.01f &&
                                  a.throttle == b.throttle,
                              "遥测 CSV 行可往返解析（导出/重放共用）");
                exportTelemetryData();
                std::ifstream ef(lastExportPath, std::ios::binary);
                std::string head;
                std::getline(ef, head);
                selfTestCheck(!lastExportPath.empty() && ef.good() && head.find("roll") != std::string::npos,
                              "导出遥测 CSV 落盘可读（带表头）");

                // 两个历史文件：输入一份、实录一份，都要真的落盘
                logCliInput("selftest-command");
                logCliTranscript("> selftest-command\r\nok");
                std::ifstream inf(inputLogPath);
                std::string inLine;
                bool hasStamp = false, hasCmd = false;
                while (std::getline(inf, inLine)) {
                    if (inLine.find("年") != std::string::npos) hasStamp = true;
                    if (inLine.find("selftest-command") != std::string::npos) hasCmd = true;
                }
                selfTestCheck(hasStamp && hasCmd, "cli_input.log 记录了命令（带中文时间）");
                std::ifstream trf(transcriptPath);
                std::string trLine, trAll;
                while (std::getline(trf, trLine)) trAll += trLine + "\n";
                selfTestCheck(trAll.find("selftest-command") != std::string::npos &&
                                  trAll.find("ok") != std::string::npos,
                              "cli_transcript.log 记录了命令 + 输出");

                // 向导日志中文时间戳
                const int before = GetWindowTextLengthW(editWizardLog);
                appendWizardLog("自检写入一行\r\n");
                const int after = GetWindowTextLengthW(editWizardLog);
                selfTestCheck(after > before, "向导日志可追加");
            }
            setPage(kPageConnect);
            auto shown2 = [](HWND h) { return h && (GetWindowLongW(h, GWL_STYLE) & WS_VISIBLE) != 0; };
            selfTestCheck(shown2(editWizardLog), "切回向导页");
            break;
        }
        default: {
            KillTimer(hwnd, 1);
            const char* env = std::getenv("ESNOW_SELFTEST_OUT");
            const std::string path = (env && *env) ? env : "gui_selftest.txt";
            std::ofstream out(path.c_str(), std::ios::binary | std::ios::trunc);
            out << "\xEF\xBB\xBF";
            out << "CF-Drone 地面站自检（隐藏窗口，真实控件 + 真实链路 + 内置模拟）\n";
            out << "链路：" << station.linkName() << "\n\n";
            out << selfTestReport;
            out << (selfTestFails == 0 ? "\n结果：全部通过\n"
                                       : Format("\n结果：%d 项失败\n", selfTestFails));
            out.close();
            g_selfTestExit = (selfTestFails == 0) ? 0 : 2;
            stopWorker();  // 先停后台线程再拆窗口，否则退出时仍会崩
            DestroyWindow(hwnd);
            break;
        }
    }
    ++selfTestStep;
}

void StationApp::drawToolbarText(HDC dc) {
    Text(dc, U8(message), 648, kToolbarY + 6, 520, messageColor, fontBody);
}

void StationApp::drawTelemetryPanel(HDC dc, RECT panel) {
    FillRound(dc, panel, RGB(247, 248, 251), RGB(214, 218, 224));
    Text(dc, L"遥测（10Hz 自动刷新）", panel.left + 14, panel.top + 10, 300, RGB(70, 78, 92),
         fontTitle);

    const int x = panel.left + 14;
    const int w = panel.right - panel.left - 28;
    int y = panel.top + 44;

    if (!haveTele) {
        Text(dc, L"等待遥测……", x, y, 240, RGB(150, 150, 150), fontBody);
        return;
    }
    const el::Telemetry& t = tele;

    Text(dc, U8(Format("姿态   横滚 %+6.2f°   俯仰 %+6.2f°", t.roll, t.pitch)), x, y, w,
         RGB(28, 28, 28), fontMono);
    y += 24;
    Text(dc, U8(Format("       偏航 %+6.2f°   角速度 %+.0f %+.0f %+.0f °/s", t.yaw, t.gx, t.gy,
                       t.gz)),
         x, y, w, RGB(28, 28, 28), fontMono);
    y += 28;
    Text(dc, U8(Format("电源   %5.2f V   油门 %4u‰   运行 %u s", t.batV, t.throttle, t.uptimeS)), x,
         y, w, RGB(28, 28, 28), fontMono);
    y += 26;

    // ---- 传感器全量 ----
    Text(dc, L"─ IMU ─", x, y, w, RGB(110, 116, 128), fontBody);
    y += 22;
    Text(dc, U8(Format("  角速度 %+6.1f %+6.1f %+6.1f °/s   样本 %u ms 前", t.gx, t.gy, t.gz,
                       t.imuAgeMs)),
         x, y, w, RGB(28, 28, 28), fontMono);
    y += 24;
    Text(dc, U8(Format("  滤波 %s   姿态有效 %s", el::teleFilterName(t.filter),
                       el::teleHasFlag(t, el::kTeleImuOk) ? "是" : "否")),
         x, y, w, RGB(28, 28, 28), fontMono);
    y += 26;

    Text(dc, L"─ 高度 ─", x, y, w, RGB(110, 116, 128), fontBody);
    y += 22;
    Text(dc, U8(Format("  融合 %5.2f m   气压 %5.2f m   激光 %5.2f m", t.altM, t.baroAltM, t.tofM)),
         x, y, w, RGB(28, 28, 28), fontMono);
    y += 24;
    Text(dc, U8(Format("  气压 %7.1f Pa  %.1f °C", t.baroPa, t.baroTempC)), x, y, w,
         RGB(28, 28, 28), fontMono);
    y += 26;

    Text(dc, L"─ 磁 / 光流 ─", x, y, w, RGB(110, 116, 128), fontBody);
    y += 22;
    Text(dc, U8(Format("  航向 %6.1f°   原始 %d / %d / %d", t.magHeading, (int)t.magX,
                       (int)t.magY, (int)t.magZ)),
         x, y, w, RGB(28, 28, 28), fontMono);
    y += 24;
    Text(dc, U8(Format("  光流 %+.2f / %+.2f m/s   质量 %u", t.flowVx, t.flowVy,
                       (unsigned)t.flowQuality)),
         x, y, w, RGB(28, 28, 28), fontMono);
    y += 26;

    Text(dc, L"─ 输出 ─", x, y, w, RGB(110, 116, 128), fontBody);
    y += 22;
    Text(dc, U8(Format("  电机 %u / %u / %u / %u ‰", t.motor[0], t.motor[1], t.motor[2],
                       t.motor[3])),
         x, y, w, RGB(28, 28, 28), fontMono);
    y += 26;

    Text(dc, U8(Format("状态：%s · %s · 遥控 %s", el::teleModeName(t.mode),
                       el::teleHasFlag(t, el::kTeleArmed) ? "已解锁" : "已上锁",
                       el::teleRcSourceName(t.rcSource))),
         x, y, w, RGB(40, 40, 40), fontBody);
    y += 24;

    // 传感器在线一览（一行四个）
    {
        char line[256];
        std::snprintf(line, sizeof(line), "传感器：气压 %s · 磁 %s · 激光 %s · 光流 %s · 实体遥控 %s",
                      el::teleHasFlag(t, el::kTeleBaroOk) ? "✓" : "✗",
                      el::teleHasFlag(t, el::kTeleMagOk) ? "✓" : "✗",
                      el::teleHasFlag(t, el::kTeleTofOk) ? "✓" : "✗",
                      el::teleHasFlag(t, el::kTeleFlowOk) ? "✓" : "✗",
                      el::teleHasFlag(t, el::kTeleExtRcOk) ? "✓" : "✗");
        Text(dc, U8(line), x, y, w, RGB(60, 66, 78), fontBody);
        y += 24;
    }

    Text(dc, U8(Format("失效保护 %s · 堆 %u KB · 周期 %u us", el::teleFailsafeName(t.failsafe),
                       t.heapFreeKb, t.loopUs)),
         x, y, w,
         el::teleHasFlag(t, el::kTeleFailsafe) ? RGB(190, 30, 30) : RGB(40, 40, 40), fontBody);
    y += 26;

    Text(dc, L"— 窗口只做监看与调参 —", x, y, w, RGB(130, 136, 148), fontBody);
    y += 24;
    Text(dc, L"解锁 / 电机测试 / 校准 / KILL / 配对 不在窗口里，", x, y, w, RGB(130, 136, 148),
         fontBody);
    y += 22;
    Text(dc, L"需要时请用命令行版（espnow_link.exe）。", x, y, w, RGB(130, 136, 148), fontBody);
}

void StationApp::drawAttitude(HDC dc, RECT panel) {
    FillRound(dc, panel, RGB(247, 248, 251), RGB(214, 218, 224));
    Text(dc, L"姿态仪", panel.left + 14, panel.top + 10, 200, RGB(70, 78, 92), fontTitle);

    const int cx = panel.left + panel.right >> 1;
    const int cy = (panel.top + panel.bottom) / 2 + 8;
    const int R = 108;

    int saved = SaveDC(dc);
    HRGN clip = CreateEllipticRgn(cx - R, cy - R, cx + R, cy + R);
    SelectClipRgn(dc, clip);

    const double roll = haveTele ? tele.roll : 0.0;
    const double pitch = haveTele ? tele.pitch : 0.0;

    // 天空/地面：先平移到圆心，再按横滚旋转，按俯仰平移地平线
    XFORM xf{};
    const double rad = roll * 3.14159265358979 / 180.0;
    xf.eM11 = (FLOAT)std::cos(rad);
    xf.eM12 = (FLOAT)std::sin(rad);
    xf.eM21 = (FLOAT)-std::sin(rad);
    xf.eM22 = (FLOAT)std::cos(rad);
    xf.eDx = (FLOAT)cx;
    xf.eDy = (FLOAT)cy;
    SetGraphicsMode(dc, GM_ADVANCED);
    SetWorldTransform(dc, &xf);

    const int horizon = (int)(pitch * 2.2);  // 每度 2.2 像素
    const int big = R * 3;
    HBRUSH sky = CreateSolidBrush(RGB(96, 150, 205));
    RECT rSky{-big, -big, big, horizon};
    FillRect(dc, &rSky, sky);
    HBRUSH ground = CreateSolidBrush(RGB(150, 120, 80));
    RECT rGround{-big, horizon, big, big};
    FillRect(dc, &rGround, ground);
    DeleteObject(sky);
    DeleteObject(ground);

    HPEN horizonPen = CreatePen(PS_SOLID, 2, RGB(255, 255, 255));
    HGDIOBJ oldPen = SelectObject(dc, horizonPen);
    MoveToEx(dc, -big, horizon, nullptr);
    LineTo(dc, big, horizon);
    SelectObject(dc, oldPen);
    DeleteObject(horizonPen);

    SetWorldTransform(dc, &xf);  // 复位
    SetGraphicsMode(dc, GM_COMPATIBLE);
    SelectClipRgn(dc, nullptr);
    RestoreDC(dc, saved);
    DeleteObject(clip);

    // 固定机体符号
    HPEN sym = CreatePen(PS_SOLID, 3, RGB(255, 210, 60));
    HGDIOBJ op = SelectObject(dc, sym);
    MoveToEx(dc, cx - 46, cy, nullptr);
    LineTo(dc, cx - 14, cy);
    MoveToEx(dc, cx + 14, cy, nullptr);
    LineTo(dc, cx + 46, cy);
    MoveToEx(dc, cx, cy - 8, nullptr);
    LineTo(dc, cx, cy + 8);
    SelectObject(dc, op);
    DeleteObject(sym);

    HPEN ring = CreatePen(PS_SOLID, 2, RGB(120, 128, 140));
    HGDIOBJ op2 = SelectObject(dc, ring);
    HGDIOBJ oldBrush = SelectObject(dc, GetStockObject(NULL_BRUSH));
    Ellipse(dc, cx - R, cy - R, cx + R, cy + R);
    SelectObject(dc, oldBrush);
    SelectObject(dc, op2);
    DeleteObject(ring);

    Text(dc, U8(Format("横滚 %+.1f°", roll)), panel.left + 10, panel.bottom - 32, 94,
         RGB(40, 40, 40), fontMono);
    Text(dc, U8(Format("俯仰 %+.1f°", pitch)), panel.left + 106, panel.bottom - 32, 94,
         RGB(40, 40, 40), fontMono);
    Text(dc, U8(Format("偏航 %+.1f°", haveTele ? tele.yaw : 0.0)), panel.left + 202,
         panel.bottom - 32, 94, RGB(40, 40, 40), fontMono);
}

void StationApp::drawChart(HDC dc, RECT panel) {
    FillRound(dc, panel, RGB(247, 248, 251), RGB(214, 218, 224));
    Text(dc, L"姿态曲线（最近 30 秒）", panel.left + 14, panel.top + 10, 300, RGB(70, 78, 92),
         fontTitle);

    RECT plot{panel.left + 46, panel.top + 38, panel.right - 12, panel.bottom - 26};
    if (plot.right - plot.left < 40 || plot.bottom - plot.top < 30) return;

    float peak = 15.0f;
    for (float v : histRoll) peak = std::max(peak, std::fabs(v));
    for (float v : histPitch) peak = std::max(peak, std::fabs(v));
    for (float v : histYaw) peak = std::max(peak, std::fabs(v));
    peak = std::ceil(peak / 15.0f) * 15.0f;
    if (peak < 15.0f) peak = 15.0f;

    HPEN grid = CreatePen(PS_SOLID, 1, RGB(226, 229, 234));
    HGDIOBJ old = SelectObject(dc, grid);
    for (int i = 0; i <= 4; ++i) {
        const int y = plot.top + (plot.bottom - plot.top) * i / 4;
        MoveToEx(dc, plot.left, y, nullptr);
        LineTo(dc, plot.right, y);
    }
    for (int i = 0; i <= 6; ++i) {
        const int x = plot.left + (plot.right - plot.left) * i / 6;
        MoveToEx(dc, x, plot.top, nullptr);
        LineTo(dc, x, plot.bottom);
    }
    SelectObject(dc, old);
    DeleteObject(grid);

    for (int i = 0; i <= 4; ++i) {
        const float v = peak - peak * 2.0f * i / 4.0f;
        const int y = plot.top + (plot.bottom - plot.top) * i / 4 - 8;
        TextR(dc, U8(Format("%+.0f°", v)), plot.left - 46, y, 40, RGB(120, 126, 138), fontBody);
    }

    if (histRoll.size() < 2) return;
    const int n = (int)histRoll.size();
    auto drawSeries = [&](const std::deque<float>& data, COLORREF color) {
        HPEN pen = CreatePen(PS_SOLID, 2, color);
        HGDIOBJ op = SelectObject(dc, pen);
        for (int i = 0; i < n; ++i) {
            const int x = plot.left + (plot.right - plot.left) * i / (kHistory - 1);
            const float v = data[(std::size_t)i];
            const int y = plot.bottom - (int)((v / peak * 0.5f + 0.5f) * (plot.bottom - plot.top));
            if (i == 0) MoveToEx(dc, x, y, nullptr);
            else LineTo(dc, x, y);
        }
        SelectObject(dc, op);
        DeleteObject(pen);
    };
    drawSeries(histRoll, RGB(214, 62, 62));
    drawSeries(histPitch, RGB(46, 150, 86));
    drawSeries(histYaw, RGB(52, 110, 214));

    Text(dc, L"— 横滚", panel.right - 190, panel.top + 12, 60, RGB(214, 62, 62), fontBody);
    Text(dc, L"— 俯仰", panel.right - 132, panel.top + 12, 60, RGB(46, 150, 86), fontBody);
    Text(dc, L"— 偏航", panel.right - 74, panel.top + 12, 60, RGB(52, 110, 214), fontBody);
}

void StationApp::drawStatus(HDC dc) {
    Text(dc, U8(linkText), kLeftX, kStatusY, 640, RGB(90, 96, 108), fontBody);
    std::string name = log.path();
    const std::size_t slash = name.find_last_of("\\/");
    if (slash != std::string::npos) name = name.substr(slash + 1);
    TextR(dc, U8(name.empty() ? std::string("日志：未开启") : ("日志：" + name)), 648, kStatusY, 524,
          RGB(140, 146, 158), fontBody);
}

void StationApp::paintAll(HWND hwnd, HDC target) {
    RECT rc;
    GetClientRect(hwnd, &rc);

    HDC mem = CreateCompatibleDC(target);
    HBITMAP bmp = CreateCompatibleBitmap(target, rc.right, rc.bottom);
    HGDIOBJ old = SelectObject(mem, bmp);
    FillRect(mem, &rc, brushBg);

    if (page == kPagePanel) {
        RECT left{kLeftX, kLeftY, kLeftX + kLeftW, kLeftY + kLeftH};
        RECT att{kAttX, kAttY, kAttX + kAttW, kAttY + kAttH};
        RECT chart{kChartX, kChartY, kChartX + kChartW, kChartY + kChartH};
        drawTelemetryPanel(mem, left);
        drawAttitude(mem, att);
        drawChart(mem, chart);

        Text(mem, L"选中参数值", kListX, kEditY + 5, 90, RGB(80, 86, 98), fontBody);
        Text(mem, L"写入前先做本地范围检查；回车也可提交", kListX + 368, kEditY + 6, 460,
             RGB(140, 146, 158), fontBody);
        drawToolbarText(mem);
        drawStatus(mem);
    }

    BitBlt(target, 0, 0, rc.right, rc.bottom, mem, 0, 0, SRCCOPY);
    SelectObject(mem, old);
    DeleteObject(bmp);
    DeleteDC(mem);
}

LRESULT CALLBACK WndProcThunk(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    StationApp* app = reinterpret_cast<StationApp*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    if (app == nullptr) {
        if (msg == WM_NCCREATE) {
            CREATESTRUCTW* cs = reinterpret_cast<CREATESTRUCTW*>(lp);
            app = reinterpret_cast<StationApp*>(cs->lpCreateParams);
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(app));
            app->hwnd = hwnd;
        } else {
            return DefWindowProcW(hwnd, msg, wp, lp);
        }
    }
    return app->handle(msg, wp, lp);
}

// 编辑框子类化：按回车直接写入
LRESULT CALLBACK CliEditSubclass(HWND h, UINT msg, WPARAM wp, LPARAM lp, UINT_PTR, DWORD_PTR ref) {
    if (msg == WM_SETFOCUS) ImmAssociateContext(h, nullptr);
    StationApp* app = reinterpret_cast<StationApp*>(ref);
    if (app && msg == WM_KEYDOWN) {
        if (wp == VK_RETURN) {
            std::string cmd = ReadWideText(h);
            if (!cmd.empty()) {
                SetWindowTextW(h, L"");
                app->runCliCommand(cmd);
            }
            return 0;
        }
        if (wp == VK_UP || wp == VK_DOWN) {
            const int n = static_cast<int>(app->cliHistory.size());
            if (n == 0) return 0;
            if (wp == VK_UP) {
                if (app->cliHistoryPos < 0) {
                    app->cliHistoryPos = n - 1;
                } else if (app->cliHistoryPos > 0) {
                    --app->cliHistoryPos;
                }
            } else {
                if (app->cliHistoryPos < 0) return 0;
                ++app->cliHistoryPos;
                if (app->cliHistoryPos >= n) {
                    app->cliHistoryPos = -1;
                    SetWindowTextW(h, L"");
                    return 0;
                }
            }
            SetWindowTextW(h, U8(app->cliHistory[app->cliHistoryPos]).c_str());
            SendMessageW(h, EM_SETSEL, static_cast<WPARAM>(-1), static_cast<LPARAM>(-1));
            return 0;
        }
    }
    return DefSubclassProc(h, msg, wp, lp);
}

LRESULT CALLBACK EditSubclass(HWND h, UINT msg, WPARAM wp, LPARAM lp, UINT_PTR, DWORD_PTR ref) {
    if (msg == WM_SETFOCUS) {
        ImmAssociateContext(h, nullptr);  // 纯英文命令，别让输入法抢键
    }
    if (msg == WM_KEYDOWN && wp == VK_RETURN) {
        StationApp* app = reinterpret_cast<StationApp*>(ref);
        if (app) app->applyParamWrite();
        return 0;
    }
    return DefSubclassProc(h, msg, wp, lp);
}

LRESULT StationApp::handle(UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
        case WM_CREATE:
            createControls();
            startWorker();
            refreshParams();
            return 0;
        case kMsgTelemetry: {
            std::unique_ptr<TelemetryBox> box(reinterpret_cast<TelemetryBox*>(lp));
            if (box) applyTelemetry(*box);
            return 0;
        }
        case kMsgWizard: {
            std::unique_ptr<std::string> text(reinterpret_cast<std::string*>(lp));
            if (text) appendWizardLog(*text);
            return 0;
        }
        case kMsgDetect: {
            if (!detectedDrone.empty()) {
                SetWindowTextW(cmbDronePort, U8(detectedDrone).c_str());
                if (!detectedMac.empty()) SetWindowTextW(editMac, U8(detectedMac).c_str());
            }
            if (!detectedRecv.empty()) SetWindowTextW(cmbRecvPort, U8(detectedRecv).c_str());
            appendWizardLog(Format("自动识别：主控 %s（MAC %s），接收机 %s\r\n",
                                   detectedDrone.empty() ? "未找到" : detectedDrone.c_str(),
                                   detectedMac.empty() ? "未知" : detectedMac.c_str(),
                                   detectedRecv.empty() ? "未找到" : detectedRecv.c_str()));
            return 0;
        }
        case kMsgPortGone: {
            refreshChannelLabel();
            setMessage("主控串口已断开（拔线/换口），已切到 ESP-NOW（若也没连就是未连接）",
                       RGB(190, 110, 20));
            log.line("链路", "主控串口断开，通道回落");
            return 0;
        }
        case kMsgCli: {
            std::unique_ptr<std::string> text(reinterpret_cast<std::string*>(lp));
            if (text) appendCliOutput(*text);
            return 0;
        }
        case WM_PAINT: {
            PAINTSTRUCT ps;
            HDC dc = BeginPaint(hwnd, &ps);
            paintAll(hwnd, dc);
            EndPaint(hwnd, &ps);
            return 0;
        }
        case WM_TIMER:
            if (wp == 1 && selfTestStep >= 0) {
                stepSelfTest();
                return 0;
            }
            break;
        case WM_ERASEBKGND:
            return 1;
        case WM_CTLCOLORSTATIC: {
            HDC dc = reinterpret_cast<HDC>(wp);
            SetBkColor(dc, RGB(255, 255, 255));
            return (LRESULT)brushBg;
        }
        case WM_COMMAND: {
            const int id = LOWORD(wp);
            const int code = HIWORD(wp);
            if (id == kIdWizScan) {
                std::vector<std::string> ports;
                {
                    std::lock_guard<std::mutex> lock(stationMutex);
                    ports = ExtractPorts(el::Station::listPorts());
                }
                for (HWND h : {cmbPort, cmbRecvPort, cmbDronePort}) {
                    SendMessageW(h, CB_RESETCONTENT, 0, 0);
                    for (const std::string& p : ports) {
                        SendMessageW(h, CB_ADDSTRING, 0, (LPARAM)U8(p).c_str());
                    }
                }
                appendWizardLog(Format("扫描到 %u 个串口\r\n", (unsigned)ports.size()));
                if (!ports.empty()) {
                    appendWizardLog("   正在识别哪个是主控（发 espnow 读 MAC）、哪个是接收机……\r\n");
                    if (bgThread.joinable()) bgThread.join();
                    bgThread = std::thread([this, ports] { autoDetectPorts(ports); });
                }
                return 0;
            }
            if (id == kIdWizRun || id == kIdWizDiag) {
                // 后台跑，避免配对/读 MAC 时窗口卡死
                diagOnly = (id == kIdWizDiag);
                if (bgThread.joinable()) bgThread.join();
                bgThread = std::thread([this] { runWizard(); });
                return 0;
            }
            if (id == kIdWizExport || id == kIdCliExport) {
                exportLogs();
                return 0;
            }
            if (id == kIdWizOpenDir || id == kIdAboutDir) {
                openDataDir();
                return 0;
            }
            if (id == kIdAboutRepo) {
                ::ShellExecuteW(nullptr, L"open", L"https://github.com/blgjsy/CF-Drone",
                                nullptr, nullptr, SW_SHOWNORMAL);
                return 0;
            }
            if (id == kIdAboutPcb) {
                ::ShellExecuteW(nullptr, L"open", L"https://oshwhub.com/malagis/esp32-mini-plane",
                                nullptr, nullptr, SW_SHOWNORMAL);
                return 0;
            }
            if (id == kIdActArm) { sendCliCommand("arm", true); return 0; }
            if (id == kIdActDisarm) { sendCliCommand("disarm", true); return 0; }
            if (id == kIdActCalLevel) { sendCliCommand("cal level", true); return 0; }
            if (id == kIdActCalGyro) { sendCliCommand("cal gyro", true); return 0; }
            if (id == kIdActMotorStop) { sendCliCommand("mt stop", true); return 0; }
            if (id >= kIdActMotor1 && id <= kIdActMotor4) {
                char cmd[32];
                std::snprintf(cmd, sizeof(cmd), "mt %d 0.05 1000", int(id - kIdActMotor1));
                sendCliCommand(cmd, true);
                return 0;
            }
            if (id == kIdCliSend) {
                std::string cmd = ReadWideText(editCliIn);
                if (!cmd.empty()) {
                    SetWindowTextW(editCliIn, L"");
                    runCliCommand(cmd);
                }
                return 0;
            }
            if (id == kIdBtnOpen) {
                openSerial();
                return 0;
            }
            if (id == kIdWizDisconnect || id == kIdBtnClose) {
                {
                    std::lock_guard<std::mutex> lock(stationMutex);
                    station.closeLink();
                }
                setMessage("链路已关闭，回到内置模拟", RGB(90, 96, 108));
                log.line("链路", "关闭链路");
                refreshParams();
                return 0;
            }
            if (id == kIdBtnRefresh) {
                refreshParams();
                return 0;
            }
            if (id == kIdBtnSave) {
                std::string err;
                bool ok = false;
                {
                    std::lock_guard<std::mutex> lock(stationMutex);
                    ok = station.saveParams(&err);
                }
                if (ok) {
                    setMessage("参数已保存到无人机 NVS（掉电保持）", RGB(30, 110, 60));
                    log.line("参数", "保存到 NVS 成功");
                } else {
                    setMessage("保存失败：" + err, RGB(190, 30, 30));
                    log.line("错误", "保存到 NVS 失败：" + err);
                }
                return 0;
            }
            if (id == kIdBtnWrite) {
                applyParamWrite();
                return 0;
            }
            if (id == kIdBtnExport) {
                exportTelemetryData();
                return 0;
            }
            if (id == kIdBtnReplay) {
                startReplay();
                return 0;
            }
            if (id == kIdBtnReplayPause) {
                toggleReplayPause();
                return 0;
            }
            if (id == kIdBtnReplaySpeed) {
                cycleReplaySpeed();
                return 0;
            }
            if (id == kIdCliHistory) {
                std::string text = "──── 最近命令历史（↑↓ 可翻，完整记录在 cli_input.log）────\r\n";
                const std::size_t from = cliHistory.size() > 30 ? cliHistory.size() - 30 : 0;
                for (std::size_t i = from; i < cliHistory.size(); ++i) {
                    text += Format("%3d  %s\r\n", (int)(i - from + 1), cliHistory[i].c_str());
                }
                if (cliHistory.empty()) text += "（还没有执行过命令）\r\n";
                text += "──────────────────────────────\r\n";
                appendCliOutput(text);
                return 0;
            }
            if (id == kIdCliClear) {
                SetWindowTextW(editCliOut, L"");
                setMessage("已清屏（历史文件没删，点「历史」或看数据目录还能找回来）", RGB(80, 86, 98));
                return 0;
            }
            if (id == kIdAboutTop) {
                const bool top = !windowTopmost;
                windowTopmost = top;
                ::SetWindowPos(hwnd, top ? HWND_TOPMOST : HWND_NOTOPMOST, 0, 0, 0, 0,
                               SWP_NOMOVE | SWP_NOSIZE);
                SetWindowTextW(GetDlgItem(hwnd, kIdAboutTop),
                               top ? L"窗口置顶：开" : L"窗口置顶：关");
                return 0;
            }
            if (id >= kIdCliQuickBase && id < kIdCliQuickBase + 8) {
                runCliCommand(kQuickCmds[id - kIdCliQuickBase].cmd);
                return 0;
            }
            if (id == kIdEditValue && code == EN_CHANGE) return 0;
            break;
        }
        case WM_SIZE:
            if (wp != SIZE_MINIMIZED) {
                layout();
                InvalidateRect(hwnd, nullptr, TRUE);
            }
            return 0;
        case WM_GETMINMAXINFO: {
            MINMAXINFO* mmi = reinterpret_cast<MINMAXINFO*>(lp);
            if (mmi) {
                mmi->ptMinTrackSize.x = kMinClientW + 16;
                mmi->ptMinTrackSize.y = kMinClientH + 39;
            }
            return 0;
        }
        case WM_SETFOCUS:
        case WM_ACTIVATE:
            // 本程序只用英文命令行：窗口一拿到焦点就摘掉输入法，免得用户以为敲不进去。
            if (HIMC old = ImmAssociateContext(hwnd, nullptr)) {
                (void)old;
            }
            return 0;
        case WM_NOTIFY: {
            NMHDR* hdr = reinterpret_cast<NMHDR*>(lp);
            if (hdr && hdr->idFrom == kIdTab && hdr->code == TCN_SELCHANGE) {
                page = TabCtrl_GetCurSel(tab);
                applyPageVisibility();
                return 0;
            }
            if (hdr && hdr->idFrom == kIdListParams && hdr->code == LVN_ITEMCHANGED) {
                NMITEMACTIVATE* nm = reinterpret_cast<NMITEMACTIVATE*>(lp);
                if (nm->iItem >= 0 && (nm->uNewState & LVIS_SELECTED) &&
                    !(nm->uOldState & LVIS_SELECTED)) {
                    selectedRow = nm->iItem;
                    if (selectedRow < (int)params.size()) {
                        const el::ParamInfo* info = el::findParamById(params[selectedRow].first);
                        if (info) {
                            SetWindowTextW(editValue, U8(el::formatParamNumber(
                                                          *info, params[selectedRow].second)).c_str());
                        }
                    }
                }
                return 0;
            }
            break;
        }
        case WM_CLOSE:
            stopWorker();
            if (bgThread.joinable()) bgThread.join();
            DestroyWindow(hwnd);
            return 0;
        case WM_DESTROY:
            stopWorker();
            if (bgThread.joinable()) bgThread.join();
            log.line("会话", "地面站窗口关闭");
            log.close();
            PostQuitMessage(0);
            return 0;
        default:
            break;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

int WINAPI WinMain(HINSTANCE inst, HINSTANCE, LPSTR cmdLine, int) {
    ::SetProcessDPIAware();
    const bool selfTest = cmdLine && std::strstr(cmdLine, "--selftest") != nullptr;

    INITCOMMONCONTROLSEX icc{};
    icc.dwSize = sizeof(icc);
    icc.dwICC = ICC_WIN95_CLASSES | ICC_LISTVIEW_CLASSES;
    ::InitCommonControlsEx(&icc);

    StationApp app;
    g_app = &app;
    if (!app.init(inst)) return 1;

    const wchar_t* kClass = L"CfDroneStationWindow";
    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = WndProcThunk;
    wc.hInstance = inst;
    wc.hCursor = ::LoadCursorW(nullptr, IDC_ARROW);
    wc.hbrBackground = CreateSolidBrush(RGB(255, 255, 255));
    wc.lpszClassName = kClass;
    RegisterClassExW(&wc);

    RECT rc{0, 0, kClientW, kClientH};
    AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
    HWND hwnd = CreateWindowExW(0, kClass, L"CF-Drone 地面站 —— 连接向导 / 首页 / 远程命令行 / 关于",
                                WS_OVERLAPPEDWINDOW,
                                CW_USEDEFAULT, CW_USEDEFAULT, rc.right - rc.left, rc.bottom - rc.top,
                                nullptr, nullptr, inst, &app);
    if (!hwnd) return 1;

    if (cmdLine && std::strstr(cmdLine, "--page=") != nullptr) {
        const char* p = std::strstr(cmdLine, "--page=");
        const int n = std::atoi(p + 7);
        app.setPage(n);
    }

    if (selfTest) {
        app.beginSelfTest();  // 不显示窗口，直接跑自检步骤
    } else {
        // 开发/拍摄用：--demo 用内置模拟填满界面（产品里没有「本地模拟」按钮，只认真机）
        if (cmdLine && std::strstr(cmdLine, "--demo") != nullptr) {
            std::string err;
            {
                std::lock_guard<std::mutex> lock(app.stationMutex);
                app.station.startSim(&err);
            }
            app.setMessage("内置模拟（--demo 调试用，真机请走连接向导）", RGB(80, 86, 98));
            app.refreshParams();
            app.refreshChannelLabel();
        }
        // 默认直接铺满工作区（用户嫌窗口小）；要固定尺寸就把这行改回 SW_SHOW
        ShowWindow(hwnd, SW_SHOWMAXIMIZED);
        UpdateWindow(hwnd);
    }

    MSG msg;
    while (GetMessageW(&msg, nullptr, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    return selfTest ? g_selfTestExit : 0;
}
