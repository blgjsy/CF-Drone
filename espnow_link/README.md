# espnow_link —— ESP-NOW 地面站（Win10+ / C++）

无人机遥控的 PC 端程序：串口接 **ESP32-S3 桥接板**，由其用 ESP-NOW 转发
**250 字节定长帧** 给无人机主控。

现在只有一个窗口程序 `espnow_gui.exe`，里面是三个页签：

| 页签 | 干什么 | 权限 |
|---|---|---|
| ① 连接向导 | 选接收机串口、填无人机 MAC、设密钥、（可选）用主控 USB 口自动同步密钥并配对 | 配对、同步密钥 |
| ② 仪表 | 遥测数字、姿态仪、姿态曲线、参数表（可改可存 NVS） | 只监看 + 调参，**没有**解锁/电机/校准/KILL |
| ③ 命令行（全权限） | 直接执行无人机上的 CLI，语法与串口完全一致 | 全权限：`arm` / `disarm` / `kill` / `cal` / `mt` / `save` |

外加两个不带窗口的产物：`espnow_link.exe`（同一套协议的命令行，脚本化/无界面时用）、
`protocol_tests.exe`（56 项协议自检）。

* 协议细节、字段偏移、校验/签名算法、重发与去重时序：[`docs/protocol.md`](docs/protocol.md)
* 只依赖 g++（MinGW-w64 或 MSVC）与 CMake ≥ 3.16，**不需要任何第三方库**
* 自检：`protocol_tests.exe` 56/56、`espnow_gui.exe --selftest` 全部通过（退出码 0）

## 界面（一个窗口四个页签）

| 页签 | 做什么 |
|---|---|
| ① 连接向导 | 接收机 COM + 主控 MAC + 密钥；可选主控 USB 口自动同步密钥、配对、**只做诊断** |
| ② 仪表 | 遥测 10Hz、姿态仪、30 秒曲线、**全部传感器原始量**（气压/温度/磁三轴/激光/光流质量）、22 项参数读写 |
| ③ 命令行（全权限） | 远程执行无人机任意 CLI 命令，语法与串口完全一致；**本地 USB 优先**，掉线自动回落 ESP-NOW |
| ④ 关于 | 项目/仓库/作者信息、数据目录、导出日志 |

## 数据目录（永久保存，下次自动读回）

`%USERPROFILE%\.ESP32-Drone-Data\`

| 文件 | 内容 |
|---|---|
| `config.ini` | 串口、主控 MAC、密钥（首次会把 exe 同目录的旧 ini 迁移过来） |
| `logs\espnow_link_<时间>.log` | 每次启动一份会话日志（含每条命令与回执） |
| `logs\telemetry_<日期>.csv` | 遥测 CSV，Excel 直接导入 |
| `cli_history.txt` | 命令行历史（↑↓ 翻，重开程序还在，保留最近 500 条） |
| `wizard.log` | 每次连接向导的完整记录（带时间戳） |
| `exports\export_<时间>\` | 「导出日志」生成的快照 |

## 快速开始

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
build/bin/protocol_tests.exe       # 56 项协议自检
build/bin/espnow_gui.exe           # 窗口主程序
build/bin/espnow_gui.exe --selftest         # 窗口自检（隐藏窗口，写 gui_selftest.txt）
build/bin/espnow_link.exe          # 命令行（全权限，可选）
```

窗口启动后停在「① 连接向导」：

1. **接收机串口**：选 ESP32-S3 桥接板的 COM 口（点「扫描端口」刷新）
2. **无人机主控 MAC**：可留空；填了就比对无人机自述 MAC，防止连错机器
3. **链路密钥**：8~16 位，两端必须一致（默认 `CF-Drone-EL-2026`）
4. **主控串口（可选）**：把 ESP32 主控用 USB 直接插电脑，选它的 COM，
   程序会顺手把密钥写进无人机 NVS，再验证配对
5. 点 **一键配置并连接**

连上后切到「② 仪表」看数据，或「③ 命令行」敲命令。
配置存在 exe 同目录的 `espnow_station.ini`，下次启动自动回填。

## 远程命令行（0x40 / 0x41）

命令行页签里输入的命令，原样发到无人机串口 CLI；输出也逐字节回到窗口：

* 输出 ≤199 字节 → 一个回执帧带回来
* 输出更长（`st` 约 900 字节）→ 无人机回「片数」，随后按 202 字节/片推 `0x41`，窗口按序号拼回
* 命令与输出同时写进日志；高危命令（`arm` / `kill` / `cal` / `mt`）只在**这个页签**里给

## 首次配对

两种方式，选一种即可：

* **向导自动**：填主控串口 → 「一键配置并连接」（同步密钥 → 0x30 取挑战 → 0x31 回挑战+HMAC → 0x32 校验）
* **命令行手动**：

```
> open COM6 115200
> pair start        # 0x30：拿回 8 字节挑战（30 秒内有效）
> pair confirm      # 0x31：8 字节挑战 + HMAC-MD5(密钥,挑战)[0..7]
> pair status       # [已配对=1][有密钥=1]
```

配对成功后，带副作用的请求（解锁/上锁/电机测试/写参数/存参数/校准/定高）才会被固件接受。

密钥规则：`key <8~16 个可打印 ASCII，不含空格>`，两端都按 **16 字节定长**存放
（短口令右补 0）。改密钥必须两端一起改（向导的「主控串口」会自动同步），改完要重新配对。

固件侧（无人机端点 + S3 桥接）的接线、烧写与联调顺序见
`D:\wrj\CF-Drone\ESP32-Drone\ESP-NOW_固件说明.md`；协议细节见 `docs/protocol.md`。

## 命令行（espnow_link.exe）常用命令

| 命令 | 作用 |
|---|---|
| `ports` / `open COM6 115200` / `close` | 列串口、切到桥接板、切回环回 |
| `sim on` / `sim off` / `sim loss <0-100>` / `sim delay <ms>` | 内置模拟器（无硬件） |
| `telem` / `watch [秒]` | 遥测快照 / 连续采样并落盘 |
| `params` / `get <名字\|0xID>` / `set <名字\|0xID> <值>` | 参数表、单读、写入 |
| `st` / `imu` / `sen` / `pid` / `cfg` / `mt 0 300 2000` | 远程 CLI（与无人机串口语法一致） |
| `arm` / `disarm` / `kill` / `cal level\|gyro` / `save` | 高危操作（只在这里） |
| `pair start` / `pair confirm` / `pair status` | 配对 |
| `key <口令>` / `dev` / `proto` / `attempts` / `timeout` | 密钥与链路参数 |
| `stats` / `log path` / `help` / `quit` | 统计、日志、帮助、退出 |

远程 CLI 在两边都能用，走同一条通道：

* 窗口：「③ 命令行」页签直接敲，或点上面那排快捷按钮（状态 st / IMU / 传感器 / PID / 配置 / 链路 / 帮助 / 日志）。
* 命令行版：`cli st`、`cli imu raw`、`cli arm`（`cli` 后面整行原样发过去）。

窗口的输入框还带命令历史：↑ / ↓ 翻最近 50 条，回车直接发。

## 自动日志

`logs/` 目录下两份：

* `espnow_link_YYYYmmdd_HHMMSS.log` —— 会话日志（命令、回执、错误），UTF-8 带 BOM
* `telemetry_YYYYMMDD.csv` —— 遥测表，列固定：
  `time,roll,pitch,yaw,gx,gy,gz,batV,altM,baroM,tofM,magHeading,flowVx,flowVy,throttle,m0,m1,m2,m3,flags,failsafe,loopUs,uptimeS,heapKB,imuAgeMs`

## 目录结构

```
src/
  main.cpp              命令行版（全权限）
  gui_main.cpp          窗口版：向导 / 仪表 / 命令行 三页签
  station.cpp           上位机门面：链路 + 模拟器 + 结构化请求 + 远程 CLI
  protocol.cpp          250 字节帧编解码、校验、签名、请求 ID 池
  link.cpp              请求/回执、重发、去重（回执缓存）
  params.cpp            22 项参数的中文名/单位/范围/默认值（本地补全）
  telemetry.cpp         80 字节遥测编解码 + CSV
  drone_sim.cpp         内置模拟无人机（含 0x40 长输出分片）
  serial_transport.cpp  串口
  loopback_transport.cpp 环回
  logger.cpp            日志（会话 + CSV）
  console_utf8.cpp      控制台 UTF-8 代码页切换
  md5.cpp               MD5 / HMAC-MD5
```

## 设计要点

1. **链路只传变量**：中文标签、单位、范围都在 `params.h` 本地补，链路里只有 ID/float/标志位
2. **一帧一请求**：250 字节定长，14 位十六进制 MD5 校验 + 14 位 HMAC-MD5 签名
3. **重发去重**：请求 ID 池 16 个，无人机端回执缓存 10 条，同 ID 重发只回放不重复执行
4. **滑动重同步**：串口脏字节不会让帧解析永久错位
5. **权限分级**：仪表页只监看 + 调参；命令行页签全权限；配对在向导里显式做
6. **远程 CLI 分片**：一帧装得下就原文回，装不下就由无人机推 `0x41` 分片，PC 拼回

## 命令行历史与数据目录

| 文件 | 内容 |
| --- | --- |
| `cli_input.log` | 只记输入过的命令，每行带中文时间戳（`2026年11月29日 14:03:21	 st`） |
| `cli_transcript.log` | 命令 + 完整输出，一次执行一个 `===== 时间 =====` 块 |
| `cli_history.txt` | 精简历史，供输入框 ↑↓ 翻（末 50 条进内存） |
| `wizard.log` | 连接向导全过程，每步带中文时间戳 |

数据目录固定为 `%USERPROFILE%\.ESP32-Drone-Data`，重装/升级程序不会丢；向导页与关于页都有「打开数据目录」「导出日志」按钮。

## 仪表页的导出与重放

- **导出遥测**：把内存里最近约 30 分钟的遥测（10 Hz）写成 CSV 到 `exports\telemetry_<时间>.csv`，列与日志 CSV 完全一致。
- **重放…**：选一份这样的 CSV，按原采样率回放；工具条上「暂停 / 继续」和「1x→2x→4x→0.5x」倍速按钮随时可切，状态栏显示 `重放 42% (420/1000) 2x`。
- 重放的数据**不会**写进当天的遥测日志，避免污染真机记录。

## 窗口

- 可自由拉伸/最大化（最小 1100×760），遥测面板、曲线、参数表会跟着长。
- 「④ 关于」页有「窗口置顶：开/关」。
- 窗口拿到焦点会自动摘掉输入法（纯英文命令，不用担心被中文输入法吃键）。
