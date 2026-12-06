# ESP-NOW 固件说明（无人机主控 + S3 接收机）

配套的上位机程序在 `D:\wrj\CF-Drone\espnow_link`（`espnow_link.exe` 命令行 / `espnow_gui.exe` 窗口）。
这里是两边固件的接线、烧写与联调顺序。

---

## 一、两个固件分别是什么

| 固件 | 目录 | 跑在哪 | 职责 |
|---|---|---|---|
| 无人机端点 | `YaoKun_Drone\`（新增 `espnow_proto.h`、`espnow_link.cpp`；`cli.ino` 加 `espnow` / `key` 命令，并把全部输出改道到 `CLI` 宏） | ESP32-D0WD 主控 | 收 250 字节请求帧 → 校验签名 → 执行 → 回 250 字节回执；配对、回执缓存、遥测/参数、**远程执行 CLI（0x40/0x41）** |
| S3 桥接 | `S3_Bridge\S3_Bridge.ino` | ESP32-S3 | 串口 ↔ ESP-NOW **原样直通**，不校验、不加包头、不改字节 |

协议本身见 `espnow_link\docs\protocol.md`。要点：**一帧 250 字节 = 一个 ESP-NOW 包**，
桥接中间不能加任何字节，否则超限直接发不出去。

---

## 二、接线

```
电脑 USB ──(串口 115200)── ESP32-S3 ──(ESP-NOW 2.4G)── ESP32 主控（无人机）
```

* S3 现在是**双接口固件**：板载 UART-USB（CH340，COM 口）和原生 USB CDC 同时监听、同时
  打印。用 `CDCOnBoot=cdc` 编的那份才带原生 USB；两种接法插哪个口都能用，程序里选对应 COM 即可。
* S3 不连 WiFi、不开热点，只把射频固定在**信道 1**（无人机 AP 默认就是信道 1）。
* 无人机不用改接线，ESP-NOW 与原来的 AP/网页共存。

---

## 三、烧写

### 3.1 无人机主控（覆盖升级，保留校准数据）

只烧 app 分区，**不要**整片烧 —— 整片烧会把 `0x9000` 的 NVS 清掉，水平校准/陀螺零偏/参数全丢。

```bat
python -m esptool --chip esp32 -p COMx -b 460800 write_flash 0x10000 ^
  "D:\wrj\CF-Drone\ESP32-Drone\Firmware\YaoKun_Drone_espnow_20261129_app_0x10000.bin"
```

新板子（Flash 全空）才需要四个文件一起烧：

```bat
python -m esptool --chip esp32 -p COMx -b 460800 write_flash ^
  0x1000  ...\YaoKun_Drone_espnow_20261129_bootloader_0x1000.bin ^
  0x8000  ...\YaoKun_Drone_espnow_20261129_partitions_0x8000.bin ^
  0xe000  ...\YaoKun_Drone_espnow_20261129_boot_app0_0xe000.bin ^
  0x10000 ...\YaoKun_Drone_espnow_20261129_app_0x10000.bin
```

### 3.2 S3 接收机（双接口版，2026-11-29）

整片镜像（新板子一次到位；会清掉 `bridge` 命名空间里学到的对端 MAC，第一次联调无所谓）：

```bat
python -m esptool --chip esp32s3 -p COMx -b 460800 write_flash 0x0 ^
  "D:\wrj\CF-Drone\ESP32-Drone\Firmware\S3_Bridge_dual_20261129_merged_0x0.bin"
```

已烧过本固件、只想升级 app 时：

```bat
python -m esptool --chip esp32s3 -p COMx -b 460800 write_flash 0x10000 ^
  "D:\wrj\CF-Drone\ESP32-Drone\Firmware\S3_Bridge_dual_20261129_app_0x10000.bin"
```

这一版加了两样东西，专门为了排查「收 0 帧」：

1. 上电立刻在两个口各打一行横幅：`[bridge] boot (uart)` / `[bridge] boot (usb)`；
2. 文本命令：敲 `PING` 回 `[bridge] PONG`、`STATUS` 回当前 peer/信道。
   所以「板子活着、串口通了、固件跑起来了」这三件事可以分开确认。

无人机端同步升级到 `YaoKun_Drone_station_20261129_app_0x10000.bin`（95 字节遥测 + `key` 命令 +
回环诊断），同样只烧 `0x10000`。

两块板都没有自动下载电路的话：**按住 BOOT 再点 RST** 进下载模式。

---

## 四、自己编译

```bat
:: 无人机（必须带两个 --libraries，否则找不到 AsyncTCP.h）
arduino-cli compile --fqbn esp32:esp32:esp32 ^
  --libraries "%USERPROFILE%\Documents\Arduino\libraries" ^
  --libraries "D:\wrj\CF-Drone\flix\flix\libraries" ^
  "D:\wrj\CF-Drone\ESP32-Drone\YaoKun_Drone"

:: S3（默认 = 走 UART-USB 口）
arduino-cli compile --fqbn esp32:esp32:esp32s3 "D:\wrj\CF-Drone\ESP32-Drone\S3_Bridge"

:: S3（走原生 USB 口才需要加这个选项）
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc "D:\wrj\CF-Drone\ESP32-Drone\S3_Bridge"
```

当前占用：无人机 89% flash / 16% RAM；S3 65% flash / 13% RAM。

---

## 五、第一次联调的顺序

1. **两边都上电**，S3 串口打印一行自检（MAC / 信道 / 对端是否已学习）。无人机串口也能用
   `espnow` 命令看到自己的配对状态与密钥指纹。
2. 电脑上：

```bat
cd D:\wrj\CF-Drone\espnow_link
build\bin\espnow_link.exe
> open COM7 115200
> ping            :: 通不上先查这里：信道、S3 是否在跑、无人机是否真的刷了新固件
> status
> pair start      :: 无人机回 8 字节挑战，命令行打印出来
> pair confirm    :: 用共享密钥算 HMAC 并提交，无人机记住 S3 的 MAC
> pair status     :: 应显示「已配对」
> telem           :: 10 Hz 快照；有数就打 note 说明链路通了
> params          :: 22 项参数，分页拉取
> set angle_kp 2.5
> log path        :: 日志文件位置
```

3. **配对之前**只放行读命令（状态/版本/读参数/遥测）；`set`、`arm`、`motor`、`cal` 会回
   `未配对：先在串口命令行执行 pair start / pair confirm`。这是故意的：写参数能改 PID，
   等于能改飞行手感，必须跟「谁有权限」绑定。

4. 图形界面（三页签：连接向导 / 仪表 / 命令行）：

```bat
build\bin\espnow_gui.exe
```

   ① 向导里填接收机串口 + 密钥（有主控 USB 口就再选一下，自动同步密钥并配对）；
   ② 仪表只监看 + 调参；③ 命令行是全权限，远程执行无人机 CLI：

```
> st            :: 900 字节输出会走 0x41 分片，窗口里照样一屏
> imu raw       :: 逐字节和串口一致
> mt 1 300 2000 :: 电机测试（全权限页签才有）
> arm           :: 解锁
```

   远程 CLI 的实现：无人机把 `Serial.print/printf/println` 全部改道到 `Print* g_cli_out`，
   `0x40` 时用 `CapturePrint` 抓输出；≤199 字节直接回，超过就回 `0xFF + 片数` 再推 `0x41` 分片。

---

## 六、现场速查

| 现象 | 先看这里 |
|---|---|
| `ping` 超时 | S3 有没有在跑（串口无 banner = 没起来）；两端信道都是 1；无人机是否真的烧了新固件（`espnow` 命令能出内容才算） |
| 有 `ping` 但 `set` 被拒 | 还没配对。`pair start` → `pair confirm`；密钥要一致 |
| 配对失败 | 比较两边密钥指纹（`espnow` 命令 / PC 端 `key` 命令）；确认 8 字节挑战在 30 秒内 |
| 换了一块无人机板子 | S3 会自动学新 MAC；但新板子没配对记录，要重新 `pair start/confirm` |
| 想强制 S3 忘掉对端 | 上电时按住 GPIO0 3 秒（打印「已清空对端记录」） |
| 中文乱码 | 用新版 `espnow_link.exe`（自动切控制台到 UTF-8）；`--diag` 可确认 |

---

## 六点五、诊断：收 0 帧怎么查

无人机串口敲 `espnow`，重点看三行：

1. `端点 已启动/未启动` —— 未启动说明 `esp_now_init()` 失败（WiFi 没起来）；
2. `信道 N` —— 必须与 S3 的信道一致（S3 默认 1）；
3. `收 X 帧` —— 一直接收 0 帧，说明 S3 的包根本没到：先把 S3 的 USB 口打开
   （115200，按一下复位）看有没有 `[bridge] ... 信道 1` 的横幅，没有就是插错 USB 口。

## 六点六、2026-11-29 实测：S3 串口一个字都不吐

现象与证据：

* 无人机主控（COM7，USB 直连）一切正常：`espnow` 显示 `端点 已启动 / 信道 1`，但 `收 0 帧`；
* S3（COM6）在 115200 / 230400 / 460800 / 921600 / 74880 / 57600 / 9600 下都读不到可读字符，
  只有复位瞬间约 300 字节二进制噪声；
* esptool 能正常读芯片（ESP32-S3、8MB PSRAM、MAC `68:ee:8f:59:7b:9c`），分区表与固件首 4KB
  都正确 —— **芯片活着、固件也在，但 UART 不输出**；
* 烧了带 boot 横幅和 `PING→PONG` 的双接口版之后，两个口依然没有输出。

结论：大概率这颗 CH340 的 TX 没接到 S3 的 UART0（GPIO43），或板子没跑到应用。排查顺序：

1. 只插 S3，看设备管理器新出现的 COM，打开后按一下 RST —— 应有 `[bridge] boot (uart)`；
2. 板子若还有原生 USB 口，烧 `CDCOnBoot=cdc` 那份、插那个口，会多出一个「USB 串行设备」COM；
3. 用 USB-TTL 直接接 S3 的 **GPIO43(TX) / GPIO44(RX) / GND**，能出横幅就是板上 CH340 走线问题；
4. 以上任一条通了，再回到向导点「只做诊断」，看到「收到 PONG，链路是通的」就说明桥接恢复正常。

## 七、改共享密钥

两边默认都是 `CF-Drone-EL-2026`（编译期常量）。

* 电脑：`key <8~16 位口令>`（也可在窗口向导第 3 栏直接填）。
* 无人机：**已支持**运行时改密钥 —— 串口执行 `key <同一口令>`，会写进 NVS 的 `espnow/key`
  并打印新的密钥指纹。也可以让窗口向导的「主控串口」自动发这条命令。
* 规则：8~16 个可打印 ASCII、不含空格；两端都按 **16 字节定长**存放（短口令右补 0），
  所以短口令不会因为「一边按 strlen、一边补零」而对不上。
* 改完密钥要**重新配对**（旧配对记录还带着旧密钥的签名能力）。
