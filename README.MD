<!-- markdownlint-disable MD041 -->

<p align="center">
  <b>CF-Drone</b> — ESP32 四旋翼飞控 + ESP-NOW 地面站<br>
  <sub>作者 Gemr · 电路板 <a href="https://oshwhub.com/malagis/esp32-mini-plane">ESP32 mini plane</a></sub>
</p>

* 本仓库仅为个人学习使用，无经营性。
* 提交很随意，想 push 就 push，有 bug 或者代码写一半也会提交，**请勿直接使用仓库代码**！

## 维护方向

本仓库现在以 **ESP32-Drone 飞控 + 配套地面站** 为主：

* **`ESP32-Drone/` —— 主要维护：无人机固件**
  * 主控固件（ESP32-D0WD，`YaoKun_Drone/`）：v1.3-fk，500 Hz 控制循环、8 种失效保护、网页遥控
  * 桥接固件（ESP32-S3，`S3_Bridge/`）：串口 ↔ ESP-NOW 双向直通，双接口（板载 CH340 与原生 USB CDC）
  * 在早期固件基础上增加了 ESP-NOW 端点（250 字节定长帧、配对、参数分页、95 字节遥测、远程 CLI）
* **`espnow_link/` —— 主要维护：Windows 地面站**
  * 一个窗口四个页签：① 连接向导 ② 首页 ③ 命令行（全权限） ④ 关于
  * C++17 + CMake，**零第三方依赖**（自带 Win32 串口、MD5 + HMAC-MD5 校验）
  * 远程执行无人机上的任意 CLI 命令，语法与串口完全一致；长输出走分片并在缺片时自动补发
  * 自动日志：`%USERPROFILE%\.ESP32-Drone-Data\`（会话日志、遥测 CSV、命令行历史、向导记录）
* `flix/` —— 早期飞控固件，保留但不再是维护重点
* `huojianfeikong/` —— 早期第三方代码，不再维护

**电路板**：[ESP32 mini plane（立创开源）](https://oshwhub.com/malagis/esp32-mini-plane)

### 当前状态（2026-12）

| 项目 | 状态 |
| --- | --- |
| 地面站 `espnow_link` | 自检 31 项全过；协议自检 56 项全过；四页签 + 参数读写 + 遥测导出/重放 + 命令行历史 |
| 无人机固件 | ESP-NOW 端点已上机跑通（`espnow` / `key` / 0x40 远程 CLI）；AP+STA 双模式已修 |
| 桥接固件 | 原生 USB CDC（`VID_303A&PID_1001`）已验证可通，`PING→PONG`、`STATUS` 可用 |
| 待办 | 真机整机试飞、光流/激光定标、把固件产物与说明同步进仓库 |

### 资料

* 电路板开源：[oshwhub.com/malagis/esp32-mini-plane](https://oshwhub.com/malagis/esp32-mini-plane)
* 本项目仓库：[github.com/blgjsy/CF-Drone](https://github.com/blgjsy/CF-Drone)
* 早期参考：[songge8/CF-Drone](https://github.com/songge8/CF-Drone)（琛光 E1_MINI）

## 快速开始

### 地面站（推荐先跑这个，不需要硬件）

```bash
cd espnow_link
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
build\bin\espnow_gui.exe        # 窗口程序
build\bin\protocol_tests.exe    # 协议自检（56 项）
```

工具链用 w64devkit（`D:\wrj\w64devkit`）或任意 MSVC；没有任何第三方库依赖。

### flix 固件

```bash
cd flix
make libs      # 安装 FlixPeriph / MAVLink / SparkFun BMP581 库
make build     # 编译
make upload    # 烧录
make monitor   # 串口监视（115200）
```

也可以直接用 Arduino IDE 打开 `flix/flix/flix.ino` 编译（库可从 Arduino 库管理器安装，或放在 `flix/flix/libraries/` 中随源码分发）。

Flix原始说明见 [flix/README.md](flix/README.md)、[flix/docs](flix/docs) 与 [flix/docs/usage.md](flix/docs/usage.md)。

## 版权与许可证

* SPDX-License-Identifier: GPL-3.0-or-later — 适用于本仓库的**原创修改部分**。
* `flix/` 目录基于 [okalachev/flix](https://github.com/okalachev/flix)：
  该上游仓库未附许可证（All rights reserved），本项目已获得原作者邮件授权，
  相关代码版权归原作者，原始版权声明保持不变。
* 随源码分发的第三方库（`flix/flix/libraries/`）：
  * FlixPeriph：MIT，Copyright (c) 2024 Oleg Kalachev
  * MAVLink：MIT，Copyright (c) 2024 Oleg Kalachev
* 本仓库的原创修改包括：ELRS CRSF 协议支持、遥控 LED、电压/电流回传、气压定高、网页遥控器等。
* 原 `CF-Drone/` 目录派生自 [songge8/CF-Drone](https://github.com/songge8/CF-Drone)，
  遵循 GPL-3.0-or-later 及其附加条款（著作权人：琛光科技 / CHERGLOWTECH），其具备一定参考价值，
  予以保留说明，本仓库的网页操控由DeepSeek重构，仅参考该项目
  **该目录已经删除，本仓库不再包含这部分代码。**

## 迁移说明

* 早期本仓库同时维护 `CF-Drone/` 与 `flix/` 两个固件目录，现已统一以 `flix/` 为准。
* 不再跟踪上游 `songge8/CF-Drone` 的更新。

## 更新

更新日志见 [NOTICE](NOTICE) 与提交记录。

## English

* This repository is for personal learning only. Do not use the code directly in production.
* Main firmware: [`flix/flix`](flix/flix). The old `CF-Drone/` folder is legacy and has been removed.
* `flix/` is based on [okalachev/flix](https://github.com/okalachev/flix), which has no license attached;
  authorization has been obtained from the original author and attribution is retained.
* Bundled third-party libraries are MIT-licensed (FlixPeriph, MAVLink).
* Original modifications are licensed under GPL-3.0-or-later.
* In case of ambiguity between Chinese and English, the Chinese version prevails.
