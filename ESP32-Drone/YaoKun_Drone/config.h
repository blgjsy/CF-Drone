// config.h - 统一硬件引脚与飞控常量配置,20260612
// 本文件合并了原 drone_pins.h 的所有条件编译引脚定义，
// 以及主文件中所有的 static const 参数（PWM、控制、滤波器等）。
// 后续任何模块只需包含本文件，即可获得全部常量。
// * @brief 淘宝店: 耀坤智联 https://shop35432590.taobao.com/
// * @brief 提供本项目所需电子元器件套件，基础元件仅需9.9元 ； 
// * @brief 哔哩哔哩B站：耀坤智联 ； 
// * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）

#ifndef CONFIG_H
#define CONFIG_H
#include <Arduino.h>
// ============================================================================
// 第零部分：固件身份信息（开机 IDENTITY 横幅 + 指纹校验用）
// 为什么放在 config.h：版本号/品牌信息全工程只允许这一处数据源，
// 以后发新版本只改这里，开机横幅、发布文档自动跟着变。
// __DATE__ / __TIME__ 是编译器内置宏，在预处理期展开为本次编译的日期时间，
// 因此每台机器固件里的 Built 字段都精确对应它真实的那一次编译。
// ============================================================================
#define FK_ID_NAME     "YaoKunS   耀坤S3自研飞控 / YaoKunDrone"  // 产品名（IDENTITY 首行）
#define FK_ID_VERSION  "v1.3-fk"                                  // 固件版本（对齐厂家 v1.3 基线 + 本改版增量）
#define FK_ID_SOURCE   "Source  : 20260613"                       // 源码基线日期（对应 .ino 头部 @version）
#define FK_ID_FORK     "Fork    : https://github.com/blgjsy/CF-Drone"  // 本改版仓库（原作者声明见下一行）
#define FK_ID_AUTHOR   "Author  : 耀坤 <espnow@163.com>"
#define FK_ID_BILI     "BiliBili : 耀坤智联  https://space.bilibili.com/3707011699050767/"
#define FK_ID_OSH      "OSHWHub  : 耀坤无人机  https://oshwhub.com/lindahe/"
#define FK_ID_TAOBAO   "Taobao   : 耀坤智联  https://shop35432590.taobao.com/"
#define FK_ID_GITHUB   "GitHub   : https://github.com/YaoKunS/"

// ----------------------------------------------------------------------------
// 注意：FK_ID_BOARD 与「火龙果品牌覆盖」必须放在第一部分【板型选择之后】，
// 因为这两段依赖 PCB_HLG_V2 等板型宏；放在身份段会永远走 #else（Board: Unknown）。
// 实际定义在本文件第一部分末尾。
// ----------------------------------------------------------------------------

// ============================================================================
// 第一部分：多 PCB 板型选择（引脚定义）
// 默认板型：经典 ESP32 → PCB_HLG_V2（火龙果 HLG 2.0 版 PCB）
//           ESP32-S3 → PCB_YaoKun_LCKFB_ESP32S3（立创 ESP32-S3 R8N8 开发板）
// 立创·ESP32S3R8N8开发板 https://lckfb.com/project/detail/lckfb-esp32s3r8n8
// ============================================================================
// 自动默认板型（需包含所有已知板型宏名）
// 按芯片自动选：经典 ESP32 → PCB_HLG_V2（火龙果 2.0）；ESP32-S3 → 立创 S3 全功能版。
// 原因：S3 板型里的 GPIO6/8/9/11 在经典 ESP32 上是 SPI Flash 脚，一用就死机。
// ============================================================================
#if !defined(PCB_YaoKun_LCKFB_ESP32S3) && \
    !defined(PCB_YaoKun_S3mini) && \
    !defined(PCB_YaoKun_S3mini_B) && \
    !defined(PCB_YaoKun_S3mini_A) && \
    !defined(PCB_HLG_V2) && \
    !defined(PCB_YaoKun_ESP32Dev)
  #if defined(CONFIG_IDF_TARGET_ESP32) && !defined(CONFIG_IDF_TARGET_ESP32S2) && \
      !defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(CONFIG_IDF_TARGET_ESP32C3)
    #define PCB_HLG_V2                 // 经典 ESP32：火龙果 HLG 2.0 版 PCB（默认板型）
  #else
    #define PCB_YaoKun_LCKFB_ESP32S3   // ESP32-S3：立创 R8N8 全功能版
  #endif
#endif
// ----------------------------------------------------------------------------
// 板型互斥检查（对齐厂家 v1.3）：同时定义两个板型宏时，引脚会互相覆盖，
// 编译出来的固件既不是 A 也不是 B，必须在预处理期就拦住。
// ----------------------------------------------------------------------------
#if defined(PCB_HLG_V2) && (defined(PCB_YaoKun_LCKFB_ESP32S3) || \
    defined(PCB_YaoKun_S3mini) || defined(PCB_YaoKun_S3mini_A) || \
    defined(PCB_YaoKun_S3mini_B) || defined(PCB_YaoKun_ESP32Dev))
#error "板型宏冲突：PCB_HLG_V2 不能与其他 PCB_YaoKun_* 板型同时定义"
#endif

// ----------------------------------------------------------------------------
// 板型行（对齐厂家 v1.3 新增的 IDENTITY: Board 行）
// 目的：同一个版本号会并行发布「S3 版」和「火龙果版」两套固件，
//       现场接串口时靠这一行区分，避免「以为烧的是 A 板固件」。
// 🔴 位置要求：必须在本段（板型宏已确定）之后，放到第零部分会永远走 #else。
// ----------------------------------------------------------------------------
#if defined(PCB_HLG_V2)
#define FK_ID_BOARD "Board   : HLG 2.0 (ESP32 classic, single LED)"
#elif defined(PCB_YaoKun_LCKFB_ESP32S3)
#define FK_ID_BOARD "Board   : YaoKun S3 (LCKFB R8N8)"
#elif defined(PCB_YaoKun_S3mini_A)
#define FK_ID_BOARD "Board   : YaoKun S1.0A (S3 Supermini)"
#elif defined(PCB_YaoKun_S3mini_B)
#define FK_ID_BOARD "Board   : YaoKun S1.0B (S3 Supermini)"
#elif defined(PCB_YaoKun_S3mini)
#define FK_ID_BOARD "Board   : YaoKun S1.0C (S3 Supermini)"
#elif defined(PCB_YaoKun_ESP32Dev)
#define FK_ID_BOARD "Board   : YaoKun D1.0 (ESP32 DevKit 30P)"
#else
#define FK_ID_BOARD "Board   : Unknown"
#endif

// ----------------------------------------------------------------------------
// 微辣火龙果 2.0 板的【品牌身份覆盖】（对齐厂家 v1.3）
// 归属关系：耀坤智联是「替微辣火龙果作者（malagis）做固件适配与维护」，
// 不是火龙果本人，两板品牌相互独立。FK_ID_FORK 行仍打印本改版仓库以示来源。
// ----------------------------------------------------------------------------
#if defined(PCB_HLG_V2)
#undef  FK_ID_NAME
#undef  FK_ID_AUTHOR
#undef  FK_ID_BILI
#undef  FK_ID_OSH
#undef  FK_ID_GITHUB
#define FK_ID_NAME   "微辣火龙果 2.0 飞控（耀坤自研飞控适配版） MildlySpicyDragon"
#define FK_ID_AUTHOR "Author  : 硬件设计 微辣火龙果（malagis）· 固件适配 耀坤智联"
#define FK_ID_BILI   "BiliBili : 微辣火龙果  https://space.bilibili.com/544479100"
#define FK_ID_OSH    "OSHWHub  : 微辣火龙果  https://oshwhub.com/malagis/esp32-mini-plane"
#define FK_ID_GITHUB "GitHub   : https://github.com/YaoKunS/ESP32-Drone"
#endif
// ============================================================================
// 编译前可修改#define PCB_HLG_V2，用于切换板型，可选值：
//   PCB_HLG_V2           - 火龙果 HLG 2.0 版 PCB（经典 ESP32，默认板型）
//   PCB_YaoKun_LCKFB_ESP32S3 - 主力全功能版本！对应Yaokun_K1.0版PCB，使用立创ESP32-S3 R8N8开发板，预留插座，可直插VL53L1x激光、PMW3901光流
//   PCB_YaoKun_S3mini_A   - 仅用于内部测试第1版,YaoKun_S1.0A使用ESP32-S3 Supermini开发板,马达引脚为4、1、9、8，预留VL53L1x激光,因引脚紧张，无光流插座
//   PCB_YaoKun_S3mini_B   - 仅用于内部测试第2版,YaoKun_S1.0B使用ESP32-S3 Supermini开发板,马达引脚为4、3、11、10，预留VL53L1x激光,因引脚紧张，无光流插座
//   PCB_YaoKun_S3mini   - 已开源，对应YaoKun_S1.0C版PCB，使用ESP32-S3 Supermini开发板,马达引脚为4、3、9、8，预留VL53L1x激光,因引脚紧张，无光流插座
//   PCB_YaoKun_ESP32Dev  -即将发布YaoKun_D1.0版PCB，全功能版！适配30P的ESP32开发板(LCEDA器件名为ESP32 DEVKIT V1），预留VL53L1x激光、PMW3901光流插座
//   PCB_YaoKun_C3mini   - 即将发布YaoKun_C3mini_1.0版PCB，适配16P的ESP32C3 Supermini开发板,马达引脚10、2、3、1，传感器I2C引脚9、8,无独立的激光、光流插座
//   PCB_YaoKun_ESP32S3-CAM  - 计划带摄像头的版本，YaoKun_ESP32S3_CAM_1.0版PCB，适配ESP32S3-CAM开发板，40针引脚
//   PCB_YaoKun_ESP32C3  - 计划YaoKun_ESP32C3_1.0版PCB，适配ESP32C3经典款/简约款开发板，32针引脚
// 后续可继续添加更多板型

// ---------- PCB_YaoKun_LCKFB_ESP32S3 硬件引脚配置（适配立创ESP32-S3 R8N8开发板） ----------
#if defined(PCB_YaoKun_LCKFB_ESP32S3)
    
    // WiFi AP 热点信息
    #define kApSsid "YaoKun_Drone"
    #define kApPass "12345678"
    
    // 第1组 I2C (MPU6050/MPU6500 惯性测量单元)
    #define kI2cSda 9   // I2C 数据线
    #define kI2cScl 8   // I2C 时钟线
    #define kMpuAddr 0x68   // MPU6050/MPU6500 设备地址

    // IMU 轴映射（根据传感器在机身上的安装方向调整）
    #define kImuSwapXY true   // 交换 X 和 Y 轴，默认true
    #define kImuFlipX  false  // 横滚方向取反，原厂国产MPU6050都是false，MPU6500模块为true
    #define kImuFlipY  false  // 俯仰方向取反，原厂国产MPU6050都是false，MPU6500模块为true
    #define kImuFlipZ  false  // Z 轴方向正常，默认false

// 关于IMU轴映射，目前已测试3种（原厂MPU6050模块、国产MPU6050、MPU6500模块），请看下面描述：
// 如果你使用其他IMU或者模块的贴装方向与“耀坤无人机”开源PCB不同，
// 请在 config.h 中依次尝试 “IMU 轴映射” 各参数true/false组合，多尝试几次！
// 每次修改后重新编译、上传，并观察 Web 姿态球地平线的地平线情况，以及横滚（Roll）和俯仰（Pitch）读数。
// 你可以把姿态球的情况，描述清楚，问AI分析，再重新修改!一般测试2-3次后，AI就可以分析给出正确的组合！
// ============================================================
// 验证方法：修改后重新编译上传，在Web浏览器里输入http://192.168.4.1
// 测试 Roll：将飞机向左倾斜约 30°，观察网页 Roll 读数应该是负值，同时姿态球应向左转（地平线左低右高）。
// 测试 Pitch：将飞机抬头（机头向上），观察网页 Pitch 读数是否为 正值（通常抬头为正），姿态球上方应显示天空。
// 即在“设置”页面观察姿态球的反应，正确的情况应该是：
// 飞机抬头（机头上仰）→ 姿态球应显示天空（俯仰角正）。
// 飞机低头（机头下俯）→ 姿态球应显示地面（俯仰角负）。
// 飞机左倾 → 横滚读数为负，姿态球地平线左低右高；飞机右倾 → 横滚读数为正，姿态球地平线左高右低；
// ============================================================
/**
    // IMU 轴映射（原厂MPU6050模块，芯片较大，手工测量约4*4mm）
    #define kImuSwapXY true   // 交换 X 和 Y 轴，默认true
    #define kImuFlipX  false   // 横滚方向取反，原厂MPU6050设置为false
    #define kImuFlipY  false   // 俯仰方向取反，原厂MPU6050设置为false
    #define kImuFlipZ  false  // Z 轴方向正常，默认false

    // IMU 轴映射（MPU6500模块）
    #define kImuSwapXY true   // 交换 X 和 Y 轴，默认true
    #define kImuFlipX  true   // 横滚方向取反，MPU6500模块为true
    #define kImuFlipY  true   // 俯仰方向取反，MPU6500模块为true
    #define kImuFlipZ  false  // Z 轴方向正常，默认false

    // IMU 轴映射（国产MPU6050，芯片较小，手工测量约3*3mm）
    #define kImuSwapXY true   // 交换 X 和 Y 轴，默认true
    #define kImuFlipX  false   // 横滚方向取反，国产MPU6050也是false
    #define kImuFlipY  false   // 俯仰方向取反，国产MPU6050也是false
    #define kImuFlipZ  false  // Z 轴方向正常，默认false
 */
 // ============================================================

    // 电机引脚 (X 型配置：机头方向位于 M4 和 M1 之间)
    #define kMotor0Pin 16    // 左前 (M4 / FL)
    #define kMotor1Pin 6     // 右前 (M1 / FR)
    #define kMotor2Pin 5     // 右后 (M2 / RR)
    #define kMotor3Pin 15    // 左后 (M3 / RL)

    // LED 指示灯（高电平有效），板载还有一个GPIO=48的LED灯可以利用
    #define led1 41  // 红色 LED（右侧）
    #define led2 7   // 绿色 LED（左侧）
    #define led3 14  // 蓝色 LED（状态）

    // 电池电压检测（ADC 输入）
    #define kVbattAdcPin 2               // ADC1_CH2，GPIO2
    #define kVbattDividerRatio 2.0f     // 分压电路100K+100K，电阻分压比（Vbat = ADC * ratio）

    // 蜂鸣器引脚
    #define BUZZER_PIN 39   // K1.0 蜂鸣器在 GPIO39，请根据实际硬件确认

    // ========== 以下为预留外设引脚（暂未使用，仅定义以备后续扩展）==========
    // SPI 总线（光流插座；MPU6500 也挂在这条总线上）
    #define kSpiMosi 18   // MOSI
    #define kSpiClk  38   // 时钟
    #define kSpiMiso 21   // MISO
    // 🔴 v1.2 实测更正：IMU 片选是 GPIO42，不是 17。
    //   17 是光流 PMW3901 的 CS —— 老版本把两者写成同一条，导致 SPI IMU 探不到。
    #define kSpiCs   42   // MPU6500/9250 片选（NCS）
    #define kFlowCsPin 17 // PMW3901 片选
    // 第二组 I2C（预留用于 VL53L1X 激光测距等）
    #define kI2c2Scl 4    // 时钟
    #define kI2c2Sda 3    // 数据
    // ELRS 接收机串口（预留）
    #define kElrsTx 12 
    #define kElrsRx 11
    // SBUS 接收机输入引脚（使用 UART 硬件反相）
    #define kSbusPin 1    // GPIO1

// ---------- PCB_YaoKun_S3mini 配置 ----------
// 适配 ESP32-S3 Supermini (S1.0版PCB，马达引脚为4、3、9、8)，引脚紧张，无光流插座
#elif defined(PCB_YaoKun_S3mini)
    
    // WiFi AP 热点信息
    #define kApSsid "YaoKun_Drone"
    #define kApPass "12345678"

    // 第1组 I2C (MPU6050)
    #define kI2cSda 6    // I2C 数据线
    #define kI2cScl 7    // I2C 时钟线
    #define kMpuAddr 0x68   // MPU6050 设备地址

    // IMU 轴映射（根据传感器在机身上的安装方向调整）
    #define kImuSwapXY true   // 交换 X 和 Y 轴，默认true
    #define kImuFlipX  false  // 横滚方向取反，原厂国产MPU6050都是false，MPU6500模块为true
    #define kImuFlipY  false  // 俯仰方向取反，原厂国产MPU6050都是false，MPU6500模块为true
    #define kImuFlipZ  false  // Z 轴方向正常，默认false

    // 电机引脚 (X 型配置：机头方向位于 M4 和 M1 之间)
    #define kMotor0Pin 8   // 左前 (M4 / FL)
    #define kMotor1Pin 4   // 右前 (M1 / FR)
    #define kMotor2Pin 3   // 右后 (M2 / RR)
    #define kMotor3Pin 9   // 左后 (M3 / RL)

    // LED 指示灯（高电平有效），注意S3mini版通常只焊接了蓝色 LED，红绿可能未焊接
    #define led1 33   // 红色 LED ,可用引脚紧张,实际PCB没有红色LED
    #define led2 34   // 绿色 LED ,可用引脚紧张,实际PCB没有绿色LED
    #define led3 1    // 蓝色 LED ,板载有一颗很小的RGB灯，可用GPIO48控制

    // 电池电压检测（ADC 输入）
    #define kVbattAdcPin 2                 // ADC1_CH2，GPIO2
    #define kVbattDividerRatio 2.0f       // 分压电路100K+100K，电阻分压比（Vbat = ADC * ratio）

    // 蜂鸣器
    #define BUZZER_PIN 13

    // 预留外设引脚（可选，与原有预留定义一致）
    // SPI 总线（预留用于光流传感器或 SPI 接口 IMU）
    #define kSpiMosi 6
    #define kSpiClk  5
    #define kSpiMiso 7
    #define kSpiCs   12
    // 第二组 I2C（预留用于 VL53L1X 激光测距等）
    #define kI2c2Scl 11
    #define kI2c2Sda 10
    // ELRS 接收机串口（预留）
    #define kElrsTx 14
    #define kElrsRx 15
    // SBUS 接收机输入引脚（使用 UART 硬件反相）
    #define kSbusPin 16

// ---------- PCB_YaoKun_S3mini_B 配置 ----------
// 适配 ESP32-S3 Supermini (S1.0B版PCB，马达引脚为4、3、11、10)，引脚紧张，无光流插座
#elif defined(PCB_YaoKun_S3mini_B)
    
    // WiFi AP 热点信息
    #define kApSsid "YaoKun_Drone"
    #define kApPass "12345678"

    // 第1组 I2C (MPU6050)
    #define kI2cSda 8    // I2C 数据线
    #define kI2cScl 9    // I2C 时钟线
    #define kMpuAddr 0x68   // MPU6050 设备地址

    // IMU 轴映射
    #define kImuSwapXY true   // 交换 X 和 Y 轴，默认true
    #define kImuFlipX  true  // 横滚方向取反，MPU6500模块为true，原厂国产MPU6050都是false
    #define kImuFlipY  true  // 俯仰方向取反，MPU6500模块为true，原厂国产MPU6050都是false
    #define kImuFlipZ  false  // Z 轴方向正常，默认false

    // 电机引脚 (X 型配置)
    #define kMotor0Pin 10   // 左前 (M4 / FL)
    #define kMotor1Pin 4    // 右前 (M1 / FR)
    #define kMotor2Pin 3    // 右后 (M2 / RR)
    #define kMotor3Pin 11   // 左后 (M3 / RL)

    // LED 指示灯
    #define led1 48   // 红色 LED,板载的LED灯、WS2812,可用GPIO48控制
    #define led2 34   // 绿色 LED,可用引脚紧张,实际PCB没有绿色LED
    #define led3 2    // 蓝色 LED,独立控制的蓝色LED


    // 电池电压检测（ADC 输入）
    #define kVbattAdcPin 1               // ADC1_CH2，GPIO1
    #define kVbattDividerRatio 2.0f      // 分压电路100K+100K，电阻分压比（Vbat = ADC * ratio）

    // 蜂鸣器
    #define BUZZER_PIN 13

    // 预留外设引脚
    #define kSpiMosi 8
    #define kSpiClk  7
    #define kSpiMiso 9
    #define kSpiCs   12
    #define kI2c2Scl 6
    #define kI2c2Sda 5
    #define kElrsTx 14
    #define kElrsRx 15
    #define kSbusPin 16

// ---------- PCB_YaoKun_S3mini_A 配置 ----------
// 适配 ESP32-S3 Supermini (S1.0A版PCB，马达引脚为4、1、9、8)，引脚紧张，无光流插座
#elif defined(PCB_YaoKun_S3mini_A)
    
    // WiFi AP 热点信息
    #define kApSsid "YaoKun_Drone"
    #define kApPass "12345678"

    // 第1组 I2C (MPU6050)
    #define kI2cSda 6
    #define kI2cScl 7
    #define kMpuAddr 0x68

    // IMU 轴映射
    #define kImuSwapXY true   // 交换 X 和 Y 轴，默认true
    #define kImuFlipX  true  // 横滚方向取反，MPU6500模块为true，原厂国产MPU6050都是false
    #define kImuFlipY  true  // 俯仰方向取反，MPU6500模块为true，原厂国产MPU6050都是false
    #define kImuFlipZ  false  // Z 轴方向正常，默认false

    // 电机引脚
    #define kMotor0Pin 8   // 左前 (M4 / FL)
    #define kMotor1Pin 4   // 右前 (M1 / FR)
    #define kMotor2Pin 1   // 右后 (M2 / RR)
    #define kMotor3Pin 9   // 左后 (M3 / RL)

    // LED 指示灯
    #define led1 33
    #define led2 34
    #define led3 3

    // 电池电压检测 
    #define kVbattAdcPin 2   // ADC1_CH2，GPIO2
    #define kVbattDividerRatio 2.0f    // 分压电路100K+100K，电阻分压比（Vbat = ADC * ratio）

    // 蜂鸣器
    #define BUZZER_PIN 13

    // 预留外设引脚
    #define kSpiMosi 6
    #define kSpiClk  5
    #define kSpiMiso 7
    #define kSpiCs   12
    #define kI2c2Scl 11
    #define kI2c2Sda 10
    #define kElrsTx 14
    #define kElrsRx 15
    #define kSbusPin 16

// ---------- PCB_YaoKun_ESP32Dev 配置（经典 ESP32 / 30P DevKit 模板） ----------
// 用途：芯片是经典 ESP32（ESP32-D0WD-V3 等）而手上还没有最终引脚表时，
//       先用这套「安全引脚」把板子跑起来（能进 CLI/网页、能扫 I2C）。
// 注意：
//   1) 经典 ESP32 的 GPIO6~11 是 SPI Flash，34~39 只能输入，绝不能乱用；
//   2) 默认 kEnableMotorOutputs=0 —— 电机引脚未确认前不驱动任何电机脚；
//   3) 确认新板接线后，把下面这些数字改成实际引脚即可。
#elif defined(PCB_YaoKun_ESP32Dev)

    // WiFi AP 热点信息
    #define kApSsid "YaoKun_Drone"
    #define kApPass "12345678"

    // 第1组 I2C（IMU，经典 ESP32 默认 21/22）
    #define kI2cSda 21
    #define kI2cScl 22
    #define kMpuAddr 0x68

    // IMU 轴映射（按实际贴装方向调整）
    #define kImuSwapXY true
    #define kImuFlipX  false
    #define kImuFlipY  false
    #define kImuFlipZ  false

    // 电机引脚（X 型：机头在 M4/M1 之间）—— 待按实际接线确认
    #define kMotor0Pin 25   // 左前
    #define kMotor1Pin 26   // 右前
    #define kMotor2Pin 27   // 右后
    #define kMotor3Pin 14   // 左后

    // LED 指示灯
    #define led1 4    // 红色
    #define led2 13   // 绿色
    #define led3 2    // 蓝色（状态）

    // 电池电压检测：ADC1（经典 ESP32 的 ADC2 与 WiFi 冲突，必须用 ADC1）
    #define kVbattAdcPin 35
    #define kVbattDividerRatio 2.0f

    // 蜂鸣器
    #define BUZZER_PIN 15

    // SPI 总线（预留给 PMW3901 光流）
    #define kSpiMosi 18
    #define kSpiClk  5
    #define kSpiMiso 19
    #define kSpiCs   23

    // 第二组 I2C（MS5611 / QMC5883L / VL53L1X）
    #define kI2c2Scl 32
    #define kI2c2Sda 33

    // ELRS 接收机串口
    #define kElrsTx 17
    #define kElrsRx 16

    // SBUS 输入（仅输入脚）
    #define kSbusPin 34

    // 调试期先不驱动电机：确认电机引脚后再改成 1（或直接删掉这一行）
    #define kEnableMotorOutputs 0

// ---------- PCB_HLG_V2 配置（微辣火龙果 2.0 版 PCB，经典 ESP32，默认板型） ----------
// 板上硬件：MPU9250（裸片，含磁力计）+ MS5611 气压计 + QMC5883L 磁罗盘
//           + VL53L1X 激光测距 + PMW3901 光流 + 有源蜂鸣器 + 1 颗板载灯（GPIO2）
//
// 引脚来源（两处交叉核对，均为 2026-11 实机验证值）：
//   ① 耀坤智联「V1.3 + 固件适配火龙果 2.0」包里的 YaoKun_Drone/config.h（PCB_HLG_V2 段）
//      —— IMU / 电机 / LED / 电压 / 蜂鸣器 / SPI / I2C2
//   ② 光流插座沿用 ESP-Drone ESPlane V1 的分配
//      —— MISO12 / MOSI13 / CLK14 / CS15（厂家 v1.3 只登记未驱动，本改版已接驱动）
//
// 🔴 经典 ESP32 只有 GPIO0~39：S3 段里出现的 42 / 41 / 39 之类编号在这里一律不能写
//    （对不存在的脚 digitalWrite 属于越界写寄存器 → 未定义行为，可能直接死机）。
//
// 🔴 GPIO12 = MTDI 捆扎脚，它决定内部 LDO 给 Flash 供电是 3.3V 还是 1.8V：
//    光流模块的 MISO 正好接在 GPIO12 上，模块上电把这条线拉高 ⇒ Flash 只拿到 1.8V
//    ⇒ 芯片连「读固件」这一步都过不去，串口表现为刷屏
//        rst:0x10 (RTCWDT_RTC_RESET), boot:0x33 (SPI_FAST_FLASH_BOOT)
//        invalid header: 0xffffffff   ← 反复出现
//    对策二选一（详见 ESP32-Drone/Docs/火龙果2.0PCB_插光流模块无法开机_eFuse修复方案_v1.0.md）：
//      A. 烧 eFuse 把 VDD_SDIO 永久锁 3.3V —— 不可逆，厂家已实测，一次到位
//      B. 光流 MISO 加 10kΩ 下拉 + 串 330Ω —— 可逆，需要焊接
//    烧过 eFuse 之后 GPIO12 就「自由」了，可以正常当 SPI MISO 用。
// 🔴 GPIO15 = MTDO 捆扎脚（光流 CS）：上电被拉低只会「没有启动日志」，不阻止启动。
#elif defined(PCB_HLG_V2)

    // WiFi AP 热点信息
    #define kApSsid "YaoKun_Drone"
    #define kApPass "12345678"

    // 第 1 组 I2C：MPU9250 + MS5611 + QMC5883L 共用这组排母（经典片 I2C0 默认脚）
    #define kI2cSda 21
    #define kI2cScl 22
    #define kMpuAddr 0x68

    // IMU 轴映射（V1.3 实测值：IMU 贴装方向与 S3 版完全一致）
    // 上电后 applyAxisMapByWhoAmI() 还会按「总线 + 芯片指纹」再覆盖一次
    #define kImuSwapXY true
    #define kImuFlipX  true
    #define kImuFlipY  true
    #define kImuFlipZ  false

    // 电机引脚（X 型：机头位于 M4 与 M1 之间）
    // 丝印 M4/M1/M2/M3 → GPIO 32/33/27/26；混控只认机体位置，不认 GPIO
    #define kMotor0Pin 32   // 左前 (M4 / FL)
    #define kMotor1Pin 33   // 右前 (M1 / FR)
    #define kMotor2Pin 27   // 右后 (M2 / RR)
    #define kMotor3Pin 26   // 左后 (M3 / RL)

    // LED 指示灯：本板只有 1 颗板载单色灯（GPIO2 → 限流电阻 → LED → GND，高电平点亮）
    // 三路逻辑灯（红/绿/蓝）由 drone_led.h 的 kLedSingle 分支合成到这一颗上
    #define led1 (-1)          // 无红色独立灯
    #define led2 (-1)          // 无绿色独立灯
    #define led3 (-1)          // 无蓝色独立灯
    #define kLedSingle 1       // 1 = 单灯板型
    #define kLedSinglePin 2    // 唯一板载灯引脚

    // 电池电压检测：GPIO35 = ADC1_CH7（🔴 ADC2 与 WiFi 互斥，热点常开时 ADC2 恒读 0）
    // GPIO35 还是「仅输入」脚，不会被误配成输出，最合适
    #define kVbattAdcPin 35
    #define kVbattDividerRatio 2.0f     // 分压 100K+100K，Vbat = ADC × ratio

    // 蜂鸣器（有源，高电平响；digitalWrite 即可，不需要方波）
    #define BUZZER_PIN 25

    // SPI 总线：MPU6500/MPU9250 走 VSPI 默认脚（SCK18 / MISO19 / MOSI23 / CS5）
    // 🔴 本板有两处 IMU 位置：21/22 的 I2C 排母（6050 系模块 + 磁罗盘 + 气压计），
    //    以及这组 VSPI 插座（6500/9250 模块）。厂家的 MPU9250 是插在 SPI 插座上的，
    //    所以下面的 kEnableSpiImuProbe 必须打开，否则 I2C 探不到 ⇒ 姿态全 0、
    //    控制循环不跑、连电机测试都像"没反应"（电机测试挂在 controlStep 里）。
    //    ImuDriver::begin() 会先试 I2C 再试 SPI，两种插座都兼容。
    #define kSpiMosi 23   // MOSI (SDI)
    #define kSpiClk  18   // SCLK
    #define kSpiMiso 19   // MISO (SDO)
    #define kSpiCs   5    // MPU6500 片选（NCS）
    #define kEnableSpiImuProbe 1   // 允许在 I2C 探测失败后走 SPI 再探一次

    // 光流 PMW3901 专用 SPI（插座分配：SDI/MOSI=13、SDO/MISO=12、SCLK=14、CS=15）
    // 🔴 MISO 落在 GPIO12（MTDI），见本段开头关于 eFuse / 下拉电阻的说明
    #define kFlowSpiMiso 12
    #define kFlowSpiMosi 13
    #define kFlowSpiClk  14
    #define kFlowCsPin   15

    // 第 2 组 I2C：VL53L1X 激光测距（SCL17 / SDA16）
    // 🔴 16/17 只在 WROOM 模组可用；WROVER 模组这两位被 PSRAM 占用
    #define kI2c2Scl 17
    #define kI2c2Sda 16

    // 传感器 I2C 拓扑（第三部分会用到，这里定义后 #ifndef 就不再覆盖）
    //   · MS5611 气压计 + QMC5883L 磁罗盘 → I2C1（与 IMU 同一排母）
    //   · VL53L1X 激光测距            → I2C2（单独的 4P 座）
    #define kSensorI2cBus 0
    #define kSensorI2cSda 21
    #define kSensorI2cScl 22
    #define kTofI2cBus 1
    #define kTofI2cSda 16
    #define kTofI2cScl 17

    // ---- 实体遥控接收机（本板唯一的遥控输入脚：GPIO4，板丝印 SBUS）----
    // 这个脚同时能接两种接收机，固件自动识别（rc_ext.ino）：
    //   · SBUS（Futaba/多数国产 RX）：100000 baud、8E2、电平反相
    //   · ELRS/CRSF 接收机          ：420000 baud、8N1、电平常规
    // 只接 RX，不需要回传 TX（遥测走 WiFi），所以 kExtRcTxPin = -1。
    #define kEnableExtRc 1
    #define kExtRcRxPin 4
    #define kExtRcTxPin (-1)
    #define kExtRcUart 1        // UART1（UART0 留给 USB 串口）
    #define kExtRcProtocol 0    // 0=自动识别 SBUS/CRSF，1=只认 CRSF，2=只认 SBUS
    #define kElrsTx (-1)
    #define kElrsRx 4           // 与 SBUS 共用同一根脚
    // SBUS 接收机输入（与上面同一个脚，仅历史命名沿用）
    #define kSbusPin 4

    // 电机引脚已按 V1.3 实测值确认 → 打开输出（🔴 首次上电请先拆桨）
    #define kEnableMotorOutputs 1

#else
    #error "Unknown PCB_TYPE! 请在 config.h 或编译选项中定义正确的板型宏"
#endif

// ------------------------ 板型派生常量（板型分支之后统一生成）------------------------
// 单灯板型标记：只有火龙果分支会主动定义 kLedSingle=1，其余板型默认 0。
// drone_led.h 用 #if kLedSingle 决定是「三灯各写各的」还是「三路逻辑灯合成一颗灯」。
// 为什么需要合成：3 灯板型的「蓝灯 = 连接状态」在单灯板上必须叠加显示，
// 否则蓝灯逻辑一跑就把红绿呼吸刷灭（现场表现就是灯乱闪、看不出状态）。
#ifndef kLedSingle
#define kLedSingle 0
#endif
#ifndef kLedSinglePin
#define kLedSinglePin led1   // 三灯板型用不到（只在 kLedSingle=1 时被引用）
#endif

// ============================================================================
// 第二部分：飞控系统常量（原主文件中的 static const 参数）
// ============================================================================

// ------------------------ 偏航扭矩符号（装机方向约定）------------------------
// 作用：混控前对 yaw_torque 乘以本系数，适配实际装机时四颗电机的旋转方向。
// 为什么需要它：
//   混控公式默认约定（俯视）：M0左前=CCW、M1右前=CW、M2右后=CCW、M3左后=CW
//   （对角线两两同向，"前桨向外"布局）。在此约定下 yaw_torque>0 产生
//   逆时针（CCW）净反扭矩，与 gz（CCW 为正）构成负反馈。
//   2026-10-23 实测 1 号机装机方向（不可改动，电机线序/桨叶均已固定）：
//     左前(GPIO16)=CW、右前(GPIO6)=CCW、左后(GPIO15)=CCW、右后(GPIO5)=CW
//   —— 与默认约定每颗都恰好相反（对角线仍两两同向，布局本身合法）。
//   若不改此符号，yaw 环会变成正反馈：表现为起飞后机头越转越快、
//   配合倾斜后推力矢量绕圈 = "螺旋升天"。
//   乘 -1 后扭矩方向整体翻转，yaw 环恢复负反馈；roll/pitch 扭矩只与电机
//   位置有关（位置没变），不受影响，无需改动。
// 为什么放在混控处翻转而不是改 kImuFlipZ：
//   kImuFlipZ 会把陀螺仪 az（垂直加速度）一起翻转，姿态球会整体翻 180°，
//   绝不能用；而且改 gz 符号会让"输入语义→期望角速度"的约定全部连锁变动。
//   在 PID 输出之后、混控之前翻转，杆向/网页摇杆/SBUS 全部不用动。
// 取值：+1.0f = 默认布局（前桨向外）；-1.0f = 全反布局（本机实测）。
static const float kYawTorqueSign = -1.0f;

// ------------------------ 电机测试安全限制 ------------------------
static const float kMotorTestMaxThrottle = 0.20f;   // 最大测试油门 (20%)
static const uint32_t kMotorTestMinMs = 100;        // 最短测试时间 (毫秒)
static const uint32_t kMotorTestMaxMs = 2000;       // 最长测试时间 (毫秒)

// ------------------------ PWM 参数（20kHz 静音）--------------------
static const uint32_t kPwmFreqHz = 20000;           // 电机 PWM 频率 20kHz（超出人耳）
static const uint8_t kPwmResolutionBits = 10;       // 10-bit 分辨率 (0~1023)
static const uint32_t kPwmMaxDuty = (1U << kPwmResolutionBits) - 1U;  // 1023

// LED 指示灯 PWM 参数（独立通道，不影响电机）
static const uint32_t kLedPwmFreqHz = 1000;
static const uint8_t kLedPwmResolutionBits = 8;
static const uint32_t kLedPwmMaxDuty = (1U << kLedPwmResolutionBits) - 1U;  // 255

// 以下通道常量保留以兼容旧版 LEDC API（新版 ledcWrite 直接用引脚号，但某些地方仍可能用到）
static const int kMotor0Ch = 0;
static const int kMotor1Ch = 1;
static const int kMotor2Ch = 2;
static const int kMotor3Ch = 3;
static const int kLed1Ch = 4;
static const int kLed2Ch = 5;

// ------------------------ 控制循环周期 ------------------------
static const uint32_t kLoopPeriodUs = 2000;         // 500Hz 控制周期 (2000us)
static const float kDtMaxSec = 0.02f;               // 最大允许 dt（秒），超过则触发保护

// ------------------------ RC 遥控与解锁参数 ------------------------
static const uint32_t kDefaultCmdTimeoutMs = 300;   // 指令超时时间（毫秒）
static const uint32_t kMinCmdTimeoutMs = 100;
static const uint32_t kMaxCmdTimeoutMs = 2000;
static const float kArmThrottleMax = 0.05f;         // 解锁时允许的最大油门值
static const float kStickCenterMax = 0.15f;         // 摇杆回中允许的偏差
static const uint32_t kArmHoldMs = 800;             // 解锁开关需保持的时间（毫秒）

// 油门零点死区：接收机的"油门最低"实测是 0.02 而不是 0（行程校准、失控保护值都有偏差）。
// 只要低于这个值就当成 0，避免「油门明明收到底了却仍被算作 2%」导致：
//   · 解锁条件里的「油门必须在最低位」一直不满足
//   · 上锁后电机仍被喂一个极小的占空比（8520 空心杯会发出吱吱声甚至缓慢转动）
static const float kThrottleZeroBand = 0.02f;

// ------------------------ 内八解锁（无解锁开关时的纯遥感解锁，参考大疆 CSC）----
// 摇杆组合：油门最低 + 偏航最右 + 横滚最左 + 俯仰最左（两个摇杆都往内下方掰到底）。
// 这样即使接收机没分配 CH5 解锁开关，也能靠手势解锁；手势需保持一段时间防误触。
// 阈值按实测校准：MC8C 接收机打内八时读到 油门0.02 / 横滚-0.48 / 俯仰-0.28 / 偏航+0.50，
// 所以三根杆的判据分别设阈值（俯仰行程偏小，单独放宽），不要用同一个数。
static const float kCscThrottleMax = 0.03f;         // 内八/外八时油门实际输入必须 <= 0.03（再低就被 kThrottleZeroBand 归零）
static const float kCscRollMin = 0.40f;             // 横滚必须 ≤ -0.40（打到左极限）
static const float kCscPitchMin = 0.20f;            // 俯仰必须 ≤ -0.20（个别遥控器俯仰行程偏小）
static const float kCscYawMin = 0.40f;              // 偏航必须 ≥ +0.40（打到右极限）
static const uint32_t kCscHoldMs = 800;             // 内八需保持的时间（毫秒）

// ------------------------ 供电与欠压保护 ------------------------
// 欠压复位：flix 原版是一上电就关掉（怕电机浪涌误触发），但代价是 3V3 掉到门限以下时
// 芯片还在跑 —— RAM 保持不住，堆链表被写成随机值（现场表现为 StoreProhibited），
// 同时板载 IMU / 气压计掉压“半死”（SPI 寄存器全读 0x00）。默认改为使能：
// 宁可欠压时干净复位一次，也不要带着坏内存继续算姿态。
// 若装了桨、电机浪涌导致误复位，再把它置 0。
#define kBrownoutResetEnabled 1

// WiFi 发射功率（dBm）：19.5 的峰值电流会拉低劣质 3V3，是“开机正常、连上网页一会儿
// 之后 IMU 掉线”的常见诱因。11 dBm 室内足够，且峰值电流小一半。
#define kWiFiTxPowerDbm 11

// 电池低压告警阈值（V）：低于它就在开机横幅与 st 里提示“射频大电流可能拉垮 3V3”
static const float kLowBattWarnV = 3.5f;

// ------------------------ 扭矩缩放（低油门时保持操控性）--------------------
static const float kDefaultTorqueScaleSlope = 2.0f;
static const float kDefaultTorqueScaleMin = 0.20f;
static const float kMinTorqueScaleSlope = 0.0f;
static const float kMaxTorqueScaleSlope = 4.0f;
static const float kMinTorqueScaleMin = 0.0f;
static const float kMaxTorqueScaleMin = 1.0f;

// ------------------------ 飞行姿态限制 ------------------------
static const float kDefaultMaxAngleDeg = 30.0f;      // 最大倾斜角度（度）
static const float kMinMaxAngleDeg = 5.0f;
static const float kMaxMaxAngleDeg = 80.0f;
static const float kDefaultMaxYawRateDps = 180.0f;   // 最大偏航角速度（度/秒）
static const float kMinMaxYawRateDps = 30.0f;
static const float kMaxMaxYawRateDps = 360.0f;
static const float kDefaultTiltDisarmDeg = 80.0f;    // 倾斜超过此值自动上锁
static const float kMinTiltDisarmDeg = 20.0f;
static const float kMaxTiltDisarmDeg = 85.0f;

// ------------------------ 遥测数据发送周期 ------------------------
static const uint32_t kDefaultTelemPeriodMs = 50;    // 50ms = 20Hz
static const uint32_t kMinTelemPeriodMs = 20;
static const uint32_t kMaxTelemPeriodMs = 500;

// ------------------------ 姿态滤波器参数 ------------------------
// Madgwick 参数
static const float kMadgwickBeta = 0.08f;            // 默认 Beta 值
static const float kMadgwickBetaMin = 0.02f;
static const float kMadgwickBetaMax = 0.14f;

// Mahony 参数
static const float kMahonyKp = 2.2f;                 // 比例增益
static const float kMahonyKi = 0.0f;                 // 积分增益（暂不使用）
static const float kMahonyIntegralLimitRads = 0.35f;
static const float kMahonySpinLimitDps = 180.0f;

// 加速度计信任度范围（用于自适应滤波器）
static const float kAccTrustHi = 0.08f;              // 信任度上限（加速度偏差小）
static const float kAccTrustLo = 0.35f;              // 信任度下限（加速度偏差大）

// 滤波器模式枚举
enum FilterMode : uint8_t {
    FILTER_MADGWICK = 0,
    FILTER_MAHONY = 1,
    FILTER_COMP = 2,
};
static const FilterMode kFilterMode = FILTER_MAHONY; // 默认使用 Mahony 滤波器

// 互补滤波参数（当选择 FILTER_COMP 时使用）
static const float kCompAlpha = 0.98f;               // 融合系数（陀螺仪占0.98，加速度计占0.02）

// 静态检测参数（用于自动水平校准）
static const float kRelevelAccTolG = 0.10f;          // 加速度模长偏离 1g 的容差（G）
static const float kRelevelGyroDps = 1.5f;           // 角速度静止阈值（度/秒）
static const uint32_t kRelevelHoldMs = 400;          // 静态保持时间（毫秒）

// 调试输出（高频姿态数据，用于上位机可视化，正常飞行时请保持 false）
static const bool kEnableSerialAttDebug = false;   

// IMU 自动检测时是否尝试 SPI 接法（MPU6500/9250 的 SPI 模块）。
//   0 = 只测 I2C（新板 MPU9250 走 I2C，避免在 SPI 引脚未接/接错时去碰 SPI 总线）
//   1 = 保留原行为：I2C 找不到时再试 SPI
// 如果你的 IMU 是 SPI 接法的模块，把它改成 1。
#ifndef kEnableSpiImuProbe
#define kEnableSpiImuProbe 0
#endif

// 调试期是否初始化电机输出（会占用 kMotor0Pin~kMotor3Pin）。
//   1 = 正常
//   0 = 完全不碰电机引脚 —— 新板引脚还没确认时建议临时设为 0，
//       避免把新板上原本是传感器/其他功能的引脚当电机驱动。
#ifndef kEnableMotorOutputs
#define kEnableMotorOutputs 1
#endif

// ============================================================================
// 第三部分：新板扩展传感器与外设（MS5611 / QMC5883L / VL53L1X / PMW3901 / ELRS）
//
// 新板在 MPU9250（含磁力计）基础上增加了：
//   - MS5611   气压计（I2C，定高的主高度源）
//   - QMC5883L 磁罗盘（I2C，航向 / 抑制偏航漂移）
//   - VL53L1X  激光测距（I2C，低空高精度高度）
//   - PMW3901  光流（SPI，水平速度估计 → 定点的基础）
//   - 蜂鸣器（已有 BUZZER_PIN，无需新增）
//
// ⚠️ 引脚说明：以下引脚先沿用原工程预留定义，等新 PCB 确定后**只需改这一处**。
//    每个功能都有独立开关（置 0 即关闭），关闭后自动降级，不影响其余功能。
// ============================================================================

// ---------------------------- 功能开关 ----------------------------
#ifndef kEnableBaro
#define kEnableBaro 1      // MS5611 气压计
#endif
#ifndef kEnableMag
#define kEnableMag 1       // QMC5883L 磁罗盘
#endif
#ifndef kEnableTof
#define kEnableTof 1       // VL53L1X 激光测距
#endif
#ifndef kEnableFlow
#define kEnableFlow 1      // PMW3901 光流
#endif
#ifndef kEnableExtRc
#define kEnableExtRc 1     // 外部实体遥控（ELRS CRSF）
#endif

// ---------------------------- 新传感器 I2C 总线 ----------------------------
// 分两条总线分别配置，因为火龙果 2.0 的接线是「气压计/磁罗盘跟 IMU 一组，激光单独一组」：
//   SENSOR_I2C → MS5611 气压计 + QMC5883L 磁罗盘（kSensorI2cBus）
//   TOF_I2C    → VL53L1X 激光测距（kTofI2cBus）
// 三颗都挂同一组总线的板子，把 kTofI2cBus 改成与 kSensorI2cBus 相同、引脚同步即可。
#ifndef kSensorI2cBus
#define kSensorI2cBus 1    // 0 = Wire（与 IMU 共用）；1 = Wire1（独立总线，默认）
#endif
#ifndef kSensorI2cSda
#define kSensorI2cSda kI2c2Sda
#endif
#ifndef kSensorI2cScl
#define kSensorI2cScl kI2c2Scl
#endif
#ifndef kSensorI2cHz
#define kSensorI2cHz 400000
#endif
#ifndef kTofI2cBus
#define kTofI2cBus kSensorI2cBus
#endif
#ifndef kTofI2cSda
#define kTofI2cSda kSensorI2cSda
#endif
#ifndef kTofI2cScl
#define kTofI2cScl kSensorI2cScl
#endif

// ---------------------------- 传感器 I2C 地址 ----------------------------
#define kBaroAddr   0x77   // MS5611（CSB 拉高=0x77，拉低=0x76；代码会自动尝试两者）
#define kBaroAddrAlt 0x76
#define kMagAddr    0x0D   // QMC5883L 固定地址
#define kTofAddr    0x29   // VL53L1X 固定地址

// ---------------------------- 光流 PMW3901（SPI） ----------------------------
// 光流可以独占一组 SPI 脚（火龙果 2.0 就是这样：12/13/14/15），也可以与 IMU 共总线。
// 未在板型段里定义时，默认沿用预留 SPI 总线（kSpi*）。
#ifndef kFlowSpiMiso
#define kFlowSpiMiso kSpiMiso
#endif
#ifndef kFlowSpiMosi
#define kFlowSpiMosi kSpiMosi
#endif
#ifndef kFlowSpiClk
#define kFlowSpiClk kSpiClk
#endif
#ifndef kFlowCsPin
#define kFlowCsPin kSpiCs   // 与 MPU6500(SPI) 共用 SPI 时需另选 CS
#endif

// ---------------------------- 外部遥控（CRSF / SBUS） ----------------------------
#ifndef kExtRcRxPin
#define kExtRcRxPin kElrsRx
#endif
#ifndef kExtRcTxPin
#define kExtRcTxPin kElrsTx
#endif
#ifndef kExtRcBaud
#define kExtRcBaud 420000   // ELRS 常用 420000
#endif
#ifndef kExtRcUart
#define kExtRcUart 1        // 使用 UART1（避开 USB 串口 UART0）
#endif
#ifndef kExtRcProtocol
#define kExtRcProtocol 0    // 0=自动（先试 CRSF 再试 SBUS），1=CRSF，2=SBUS
#endif
// 协议编号（rc_ext.ino 内部与 CLI 共用）
//   None/Auto 都是 0：Auto 只用在 kExtRcProtocol 的配置语义里，
//   运行时 rcExtProtocolActive() 返回 0 表示「还没认出来/没接」。
#define kExtRcProtoNone 0
#define kExtRcProtoAuto 0
#define kExtRcProtoCrsf 1
#define kExtRcProtoSbus 2
#define kExtRcProtoSbusNInv 3   // 内部用：SBUS 非反相（少数接收机/中间加了反相器）
#define kExtRcSyncByte      0xC8     // CRSF 帧头
#define kExtRcTypeChannels  0x16     // CRSF 通道帧类型
#define kExtRcTypeLinkStats 0x14     // CRSF 链路统计帧类型
static const uint32_t kExtRcBaudSbus = 100000;  // SBUS 固定 100k、8E2、反相
static const uint8_t  kExtRcSbusHeader = 0x0F;  // SBUS 帧头
static const uint8_t  kExtRcSbusFooter = 0x00;  // SBUS 帧尾（含故障标志位变体 0x04/0x14/0x24）
static const uint32_t kExtRcTimeoutMs = 120;   // 超过此时长无有效帧 = 实体遥控失联
static const uint32_t kExtRcProbeMs = 600;     // 自动识别时每种协议各试多久
static const uint8_t  kExtRcArmChannel = 4;    // 默认 CH5 作为解锁/模式通道（0 起）
static const float    kExtRcArmThreshold = 0.5f; // 通道归一化值 > 此值视为请求解锁
static const float    kExtRcStickDeadband = 0.03f;

// 通道顺序（0 起，即 CH1=0）：默认 AETR = 副翼/升降/油门/方向
// 如果遥控器是 Futaba 系 TAER（油门在 CH1）或其他顺序，改这里即可，不用改代码。
// 判断方法：进 CLI 打 rc raw，油门杆推到底再推高，看哪一路从 1000 涨到 2000。
#ifndef kExtRcChRoll
#define kExtRcChRoll     0
#endif
#ifndef kExtRcChPitch
#define kExtRcChPitch    1
#endif
#ifndef kExtRcChThrottle
#define kExtRcChThrottle 2
#endif
#ifndef kExtRcChYaw
#define kExtRcChYaw      3
#endif

// 控制优先级（冲突时谁说话算数）
static const uint8_t kRcPriorityExtFirst = 0;  // 实体遥控优先（默认）
static const uint8_t kRcPriorityWebFirst = 1;  // 网页遥控优先
static const uint32_t kWebCmdFreshMs = 300;    // 网页遥控指令新鲜度阈值

// ---------------------------- 气压定高（我们的创新点） ----------------------------
static const float kAhKp = 0.60f;            // 高度误差(米) → 油门修正
static const float kAhKi = 0.10f;            // 高度误差积分
static const float kAhKd = 0.25f;            // 垂直速度(米/秒) → 阻尼
static const float kAhMaxCorr = 0.35f;       // 油门修正限幅
static const float kAhDeadbandM = 0.05f;     // 高度死区（米）
static const float kAhTofMaxM = 2.0f;        // 激光测距有效上限（超过改用气压计）
static const float kAhBaseThrottle = 0.45f;  // 未采集到有效基准油门时的默认悬停油门
static const float kAhExitThrottle = 0.25f;  // 油门摇杆相对启用位置偏移超过此值退出定高
static const float kAhMinThrottle = 0.10f;   // 定高输出最小油门（防止电机停转）
static const float kAhIntegralLimit = 1.0f;  // 积分限幅

#endif // CONFIG_H


