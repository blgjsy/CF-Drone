# ESP32-Drone（耀坤飞控）项目总览

> 本文件由 assistant 依据仓库源码、README、Docs 与 git 历史整理，作为项目的「一页纸索引」。详细原理见仓库 `README.md`（18+ 章、约 126 KB）。

- **仓库**：`D:\wrj\CF-Drone\ESP32-Drone`（remote：https://github.com/YaoKunS/ESP32-Drone.git）
- **当前分支 HEAD**：`53542f7 chore(firmware): 移除 20261023 旧版固件发布件（已被 20261025 版取代）`
- **许可**：GPL v3
- **仓库体积**：约 89 MB（含 Docs 图片、固件 bin、Arduino 构建缓存）
- **固件版本**：主线发布 `v1.1`（20261025 打包）；工作区标注当前开发版为 `v1.3-fk`（2026-11-22）
- **代码规模**：约 9946 行 C/C++（含注释），前端单页应用约占 1/3

---

## 1. 这是什么

基于 **ESP32-S3**（兼容经典 ESP32）的四轴飞控固件，跑在 **Arduino 框架**上。把姿态解算、串级 PID、安全保护、遥测、浏览器遥控整合进一份可读代码里。

- 不依赖上位机/地面站：飞控自建 WiFi 热点（`YaoKun_Drone`），手机连上打开 `http://192.168.4.1/` 即可操控、调参、看姿态。
- 定位不是「玩具」，而是**能被读懂、能被修改的教学与验证平台**：常数有出处、非直觉设计写了「为什么」。
- 机架就是 PCB：立创免费打样的板子里直接插 ESP32-S3 核心板 + MPU6050/6500 + 4×8520 空心杯电机 + 65 mm 桨。

### 能力边界（关键）

| | 说明 |
|---|---|
| 能做 | 姿态自稳（松杆自动回水平）、横滚/俯仰/偏航三轴可控、手动油门 |
| 不能做 | 定点悬停。松杆保持既有水平速度继续飘，松油门掉高度 |
| 原因 | 原始设计只有六轴 IMU，无 GPS/气压/激光/光流/磁罗盘 |

> 定高/定点已在 `sensors.ino` + `alt_hold.ino` 接入（MS5611 / VL53L1X / PMW3901），但位置环与光流标定仍是未完成项。

---

## 2. 技术栈与硬件

| 项目 | 内容 |
|---|---|
| 主控 | ESP32-S3（默认 立创 ESP32-S3 R8N8 全功能板，兼容 S3 Supermini 系列；亦支持经典 ESP32） |
| IMU | MPU6050（I2C）或 MPU6500/9250（SPI），开机自动探测 |
| 动力 | 4 路 LEDC 硬件 PWM，20 kHz / 10 bit |
| 通信 | WiFi SoftAP + WebSocket + HTTP（单页前端全内嵌，无外部资源） |
| 存储 | NVS 命名空间 `"drone"` 保存参数 |
| 扩展传感器 | MS5611（气压）、QMC5883L（磁）、VL53L1X（激光）、PMW3901（光流，独立 HSPI；2026-12-26 由 VSPI 纠正，原来与 IMU 的全局 SPI 撞总线） |
| 实体遥控 | SBUS / ELRS-CRSF 双协议自动识别（GPIO4 单脚） |
| 第三方库 | `ESPAsyncWebServer` + `AsyncTCP`（S3 建议用 esphome/AsyncTCP master） |
| 开发环境 | Arduino IDE 2.x（esp32 core ≥ 2.0.14）/ Arduino CLI / PlatformIO |

---

## 3. 目录结构

```
ESP32-Drone/
├─ YaoKun_Drone/          # 固件源码（Arduino 工程，打开 YaoKun_Drone.ino）
├─ Firmware/              # 发布固件 bin + 指纹与烧录说明（中/英）
├─ Docs/                  # Description.md、fig/（架构图）、img/、README 的 docx/html/pdf
├─ docs_img/              # README 用图（elrs.png / sbus.png）
├─ README.md              # 中文完整技术文档（主文档）
├─ README_EN.md           # 英文版
└─ LICENSE                # GPL v3
```

### 固件源码职责（16 个文件）

| 文件 | 行数 | 职责 |
|---|---|---|
| `YaoKun_Drone.ino` | 851 | 主入口 setup/loop、`controlStep()` 控制流水线、WiFi/Web 启动、电压告警 |
| `cli.ino` | 1401 | 串口 CLI：状态/参数/校准/电机测试/定高/调试 + 分级帮助 |
| `sensors.ino` | 722 | MS5611 / QMC5883L / VL53L1X / PMW3901 驱动（非阻塞、可降级） |
| `rc_ext.ino` | 571 | SBUS / CRSF 自动识别 + 链路统计 + CRC + `rc probe` 体检 |
| `alt_hold.ino` | 187 | 气压/激光定高（高度闭环 + 垂直速度阻尼） |
| `drone_types.h` | 521 | 公共契约：结构体、枚举、inline 工具、跨模块 extern |
| `config.h` | 849 | 多板型条件编译 + 全部常量（引脚/PWM/PID/阈值） |
| `hardware.ino` | 1105 | 硬件驱动 + Madgwick/Mahony/MPU6050/MPU6500/ImuDriver |
| `drone_imu.h` | 209 | 五个类声明 + `accelToRollPitchDeg` / `isImuStationary` |
| `drone_pid.h` | 184 | 位置式 PID，带积分抗饱和与输出限幅 |
| `log.ino` | 84 | 事件日志环形缓冲（32 条），`setStatusMsg()` 自动记录 |
| `rc.ino` | 418 | 遥控指令临界区、控制优先级仲裁、WebSocket 回调与下行解析 |
| `control.ino` | 81 | 5 个 PID 实例、增益应用、脏标志热更新 |
| `failsafe.ino` | 357 | 解锁条件、状态机、上锁/急停、CLI 强制解锁，独立于控制算法 |
| `storage.ino` | 208 | NVS 参数加载保存、二次限幅、恢复默认 |
| `telemetry.ino` | 136 | 遥测 JSON 组帧与周期门控 |
| `drone_led.h` / `drone_buzzer.h` | 209 / 81 | LED 模式与呼吸算法 / 14 种音效状态机 |
| `drone_web_ui.h` | 1772 | 内嵌单页前端（姿态球、调参、电机测试、日志） |

---

## 4. 架构与控制

**五层分层**：表现层（Web/CLI）→ 决策层（failsafe/状态机）→ 感知层（IMU/传感器）→ 硬件驱动层（`hardware.ino`）→ 配置与存储（`config.h` / NVS）。层间只经 `drone_types.h` 通信，换板型只改 `config.h`。

**主循环**：`loop()` 只做三件事——刷新 LED、推进蜂鸣器、判断控制周期是否到；未到就 `delayMicroseconds(50)` 让出 CPU。到点用累加器补齐错过的时隙，避免周期漂移。

**控制**：500 Hz 固定周期；横滚/俯仰 = 角度外环 + 角速率内环；偏航 = 单环角速率；X 型混控矩阵；低油门扭矩缩放；积分抗饱和。

**姿态解算**：Madgwick / Mahony / 互补滤波三选一（可热切换）+ 加速度计信任度自适应；四轴开关（SwapXY / FlipX / FlipY / FlipZ）做 IMU 安装方向软件重映射，SwapXY 时两轴角速度同时取反以保持右手系。

---

## 5. 板型与引脚

板型差异全部集中在 `config.h` 开头的条件编译，未定义时按芯片自动选择（经典 ESP32 → `PCB_HLG_V2`；ESP32-S3 → `PCB_YaoKun_LCKFB_ESP32S3`）。

| 板型宏 | 硬件 | 电机引脚 |
|---|---|---|
| `PCB_HLG_V2`（经典 ESP32 默认） | 火龙果 HLG 2.0（MPU9250/MS5611/QMC5883L/VL53L1X/PMW3901） | 32 / 33 / 27 / 26 |
| `PCB_YaoKun_LCKFB_ESP32S3`（S3 默认） | 立创 ESP32-S3 R8N8 全功能板（K1.0） | 16 / 6 / 5 / 15 |
| `PCB_YaoKun_S3mini` | S1.0C Supermini | 8 / 4 / 3 / 9 |
| `PCB_YaoKun_S3mini_B` | S1.0B 内测 | 10 / 4 / 3 / 11 |
| `PCB_YaoKun_S3mini_A` | S1.0A 内测 | 8 / 4 / 1 / 9 |
| `PCB_YaoKun_ESP32Dev` | 经典 ESP32 / 30P DevKit 备用模板 | 25 / 26 / 27 / 14 |

> S3 板型用到 GPIO6/8/9/11，这些在经典 ESP32 上是 Flash 引脚，混用会死机。S3mini 系列引脚紧张，红绿 LED 可能未焊。

---

## 6. 编译与烧录要点

1. Arduino IDE 打开 `YaoKun_Drone/YaoKun_Drone.ino`（同目录 .ino/.h 会被自动纳入，别只拷单文件）。
2. 开发板：经典 ESP32 → `ESP32 Dev Module`；S3 → `ESP32S3 Dev Module`；上传速度 921600（不稳降 115200）。
3. 库：`ESPAsyncWebServer` + `AsyncTCP`；S3 上官方 AsyncTCP 可能编译报错，改用 `git clone https://github.com/esphome/AsyncTCP.git` 放进 `libraries`。
4. 串口 115200，正常启动打印 `Boot...` → `LEDC attach: 1 1 1 1` → `Detected MPU6050 (I2C)` → `Gyro calibration done` → `Ready. Open http://192.168.4.1/`。

**两个坑（务必记住）**

- **别用 `esptool merge_bin` 整片烧**：会覆盖 `0x9000` 的 NVS，WiFi 名、IMU 识别结果、调好的 PID 全丢。调试期只用 IDE「上传」（只写 app 分区）。
- **烧完停在下载模式**（`boot:0x0 DOWNLOAD waiting for download`）：先 `--before no-reset` 确认能连，回读 `0x10000` 首字节应为 `0xE9`；用 `--after watchdog-reset` 跳出，别用 `hard-reset`。

---

## 7. 固件产物（Firmware/）

| 文件 | 说明 |
|---|---|
| `YaoKunS_耀坤S3自研飞控_v1.1_耀坤智联_20261025_merged.bin` | S3 自研飞控整片合并镜像（v1.1，20261025） |
| `YaoKunS_..._指纹与烧录说明.md` / `.txt` / `..._Fingerprint_and_Flashing_Guide.md` | 开机 IDENTITY 指纹与烧录说明（中/英） |
| `YaoKun_Drone_v1.3_esp32_{bootloader_0x1000, partitions_0x8000, boot_app0_0xe000, app_0x10000, merged_0x0}.bin` | 经典 ESP32 分片/合并镜像（v1.3） |
| `YaoKun_Drone_v1.3_s3_{bootloader_0x1000, partitions_0x8000, app_0x10000, merged_0x0}.bin` | ESP32-S3 分片/合并镜像（v1.3） |

烧录地址：`0x1000` bootloader、`0x8000` partitions、`0xe000` boot_app0、`0x10000` app、`0x0` merged 整片。开机串口会打 `IDENTITY` 指纹横幅（`config.h` 的 `FK_ID_*` 宏）。

---

## 8. 使用方法与调参

- 上电 → 连热点 `YaoKun_Drone` → 浏览器开 `http://192.168.4.1/`。
- 网页：姿态球、PID 在线调参、电机测试滑块、日志、固件版本与编译时间、解锁/上锁。
- 解锁方式：网页按钮 / CLI `arm` / **内八、外八摇杆手势**（阈值按 MC8C 实测校准）。
- CLI（串口 115200）：`arm` / `disarm`（强制放行）、状态与参数查询、陀螺/水平校准、电机测试、`tof probe`、`flow probe`、`rc probe`（SBUS/CRSF 输入体检）、`alt` 定高相关。
- 调参顺序：先确认姿态球方向正确 → 再调角速率环 P/D → 最后角度环 P。飞行前确认电池电压检测与 failsafe 阈值。

---

## 9. 版本沿革（git 历史摘要）

| 版本/提交 | 内容 |
|---|---|
| v1.0（2026-10） | 自研飞控首个发布：单文件 bin + 指纹烧录说明 |
| v1.1（2026-10-23） | ① 关闭 brownout 复位（修地面临界油门重启）② 偏航环加 Ki=0.005（消匀速自旋）③ `kYawTorqueSign` 适配电机布局（修起飞自旋） |
| 2026-10-25 | 热点密码更正、重新编译打包 v1.1；README 中英文同步 |
| v1.3-fk（2026-11-22，工作区） | HLG 2.0 真实引脚、单灯合成层、Board 身份行、S3 片选修正 GPIO42；SBUS/CRSF 双协议自动识别；`arm`/`disarm` 强制放行；IMU 总线自动轴映射 + SPI 插座识别；MS5611/QMC5883L/VL53L1X/PMW3901 驱动；气压/激光定高；控制优先级；内外八手势解锁；网页显示固件版本+编译时间 |

---

## 10. 扩展路线与待办

| 优先级 | 事项 | 状态 |
|---|---|---|
| 高 | VL53L1X + PMW3901 悬停 | 驱动已接入，位置环 + 光流标定未做 |
| 高 | 气压定高 | 已实现（MS5611 + 激光优先），缺自动起降流程 |
| 中 | SBUS 接收机 | ✅ v1.3 已实现（SBUS/CRSF 自动识别） |
| 中 | QMC5883L 磁融合 | 仅上报 `hdg`，未进解算；需先做硬磁/软磁校准 |
| 中 | 飞行日志 / 黑匣子 | 未做（姿态、电机输出、故障写 SPI Flash，Web 导出） |
| 低 | MAVLink（QGC 兼容） | 未做，与「零依赖单页」取向冲突 |
| 低 | 代码拆分 | `controlStep()` 拆模块、`hardware.ino` 按驱动拆四文件 |

> README 的判断：如果只做一件事，做定高——它把「手动飞行」变成「能松杆的飞行」，是从「能飞」到「好用」的分水岭。

---

## 11. 关键约束与踩坑清单

1. `.ino` 会被 IDE 自动生成原型并强制包含；`.h` 不会——跨模块声明统一放 `drone_types.h`。
2. `drone_pid.h` 用到 `clampf()`（定义在 `drone_types.h`），包含顺序必须「被依赖者在前」。
3. `kEnableSerialAttDebug=true` 会 100 Hz 打 `ATT,roll,pitch,yaw`，阻塞串口会挤占 500 Hz 控制周期，正常飞行必须 false。
4. 高负载下 `loop()` 用累加器补时隙，改动控制周期时别破坏这个时间基准。
5. 换 IMU 模块优先改四个轴映射开关，不要在驱动里硬改。
6. S3 与经典 ESP32 的引脚可用性不同，跨板复制 `config.h` 前先核对 Flash 脚。
7. 合并镜像烧录 = 清 NVS，出厂参数会一起没。

---

## 12. 快速上手清单

- [ ] `git clone` 或直接用本目录 → Arduino IDE 打开 `YaoKun_Drone.ino`
- [ ] 装 esp32 core ≥ 2.0.14 + ESPAsyncWebServer + esphome/AsyncTCP
- [ ] 核对 `config.h` 板型宏与实物一致
- [ ] IDE 上传（不要 merge_bin），串口 115200 看启动日志
- [ ] 连热点 `YaoKun_Drone` → `http://192.168.4.1/` → 看姿态球方向
- [ ] 水平校准 → 电机测试（去桨）→ 装桨 → 低油门试飞
- [ ] 调 PID：角速率环 P/D 先，角度环 P 后
