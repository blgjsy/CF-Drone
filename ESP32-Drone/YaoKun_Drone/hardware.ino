/**
 * @file hardware.ino
 * @brief 硬件驱动实现（LED、蜂鸣器、电机、IMU）,20260612
 * @brief 淘宝店: 耀坤智联（提供本项目所需电子元器件套件，基础元件仅需9.9元） ； 
 * @brief 哔哩哔哩B站：耀坤智联 ； 
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 * 本文件包含所有底层硬件相关的函数实现和全局变量定义。
 * 这些函数在 drone_types.h 中声明，供主程序调用。
 * 模块化拆分后，所有硬件代码集中在此，便于维护和移植。
 
 */

#include "drone_types.h"
#include "drone_led.h"
#include "drone_buzzer.h"
#include "drone_imu.h"
#include "config.h"

// ============================================================
// 1. LED 硬件实现
// ============================================================

// LED 全局变量定义
LedMode g_led_mode = LED_BOOT; // 当前 LED 模式

/**
 * @brief LED 硬件初始化
 * 
 * 功能：
 *   - 将红色、绿色 LED 引脚分别绑定到 LEDC 通道 4 和 5（与电机通道 0~3 完全隔离）
 *   - 将蓝色 LED 引脚配置为普通 GPIO 输出
 *   - 初始全部熄灭
 * 
 * 注意：后续写入 PWM 时直接使用 ledcWrite(pin, duty) 通过引脚号输出，
 *       ESP32 内部会自动根据引脚找到对应的通道（4 或 5），
 *       从而与电机通道完全分离，避免资源冲突。
 */
bool g_leds_ok = false;   // LED 引脚是否全部可用（ledInit 里判定，setLeds/setBlueLed 会检查）

void ledInit() {
#if kLedSingle
    // ---------- 单灯板型（火龙果 2.0）：只有一颗灯，走 PWM 合成 ----------
    // 引脚合法性必须先查：ledcAttachChannel() 不检查引脚存在性，
    // 对不存在的引脚（例如经典 ESP32 上的 GPIO41）会越界访问并卡死。
    g_leds_ok = pinCanOutput(kLedSinglePin);
    if (!g_leds_ok) {
        Serial.printf("[led] 警告：单灯引脚 %d 在当前芯片上不可用，已跳过 LED 初始化\n",
                      (int)(kLedSinglePin));
        return;
    }
    // 唯一一颗灯挂到通道 4（电机占 0~3，不重叠）；三路逻辑状态由 drone_led.h 合成
    ledcAttachChannel(kLedSinglePin, kLedPwmFreqHz, kLedPwmResolutionBits, 4);
    ledWriteLevel(kLedSinglePin, 0.0f);
    setLeds(0.0f, 0.0f);
    setBlueLed(false);
    Serial.printf("[led] 单灯板型：LEDC attach 成功（GPIO%d）\n", (int)(kLedSinglePin));
#else
    // ---------- 三灯板型：红/绿 PWM + 蓝数字 ----------
    // 先判断引脚在当前芯片上是否可用（同上：ledcAttachChannel 不做校验）
    g_leds_ok = pinCanOutput(led1) && pinCanOutput(led2) && pinCanOutput(led3);
    if (!g_leds_ok) {
        Serial.printf("[led] 警告：LED 引脚 %d/%d/%d 在当前芯片上不可用，已跳过 LED 初始化\n",
                      (int)(led1), (int)(led2), (int)(led3));
        return;
    }

    // 红色 LED 绑定到通道 4，绿色 LED 绑定到通道 5
    // 使用 ledcAttachChannel 手动指定通道，确保与电机通道（0~3）不重叠
    ledcAttachChannel(led1, kLedPwmFreqHz, kLedPwmResolutionBits, 4);
    ledcAttachChannel(led2, kLedPwmFreqHz, kLedPwmResolutionBits, 5);

    // 初始化蓝色 LED 为普通 GPIO 输出，初始熄灭
    pinMode(led3, OUTPUT);
    digitalWrite(led3, LOW);

    // 初始全部熄灭
    setLeds(0.0f, 0.0f);
    setBlueLed(false);
#endif
}

/**
 * @brief LED 状态更新函数
 * 
 * 根据全局变量 g_led_mode 的值，设置红绿 LED 的显示模式。
 * 此函数在 loop() 中周期性调用（约 500Hz），实现非阻塞呼吸、闪烁效果。
 */
void ledUpdate() {
    const uint32_t now_ms = millis();   // 当前毫秒时间戳

    switch (g_led_mode) {
        // ---------- 启动模式：红绿交替闪烁 ----------
        case LED_BOOT:
            {
                const uint32_t period_ms = 220;   // 交替周期 220ms
                // 每 220ms 切换一次，right_on 为 true 时红色亮绿色灭，false 时红色灭绿色亮
                const bool right_on = ((now_ms / period_ms) & 1U) == 0U;
                setLeds(right_on ? 1.0f : 0.0f, right_on ? 0.0f : 1.0f);
            }
            break;

        // ---------- 故障保护模式：红绿同时快速闪烁 ----------
        case LED_FAILSAFE:
            {
                const uint32_t period_ms = 120;   // 闪烁周期 120ms
                const bool on = ((now_ms / period_ms) & 1U) == 0U;
                const float level = on ? 1.0f : 0.0f;
                setLeds(level, level);            // 红绿同亮同灭
            }
            break;

        // ---------- 解锁等待模式：红绿同时慢闪 ----------
        case LED_ARMING:
            {
                const uint32_t period_ms = 300;   // 闪烁周期 300ms
                const bool on = ((now_ms / period_ms) & 1U) == 0U;
                const float level = on ? 1.0f : 0.0f;
                setLeds(level, level);
            }
            break;

        // ---------- 已解锁模式：红绿常亮 ----------
        case LED_ARMED:
            setLeds(1.0f, 1.0f);
            break;

        // ---------- 已上锁/待机模式：红绿同步呼吸灯（默认）----------
        case LED_DISARMED:
        default:
            {
                const float level = breatheLevel(now_ms, 1400);   // 呼吸周期 1.4 秒
                setLeds(level, level);
            }
            break;
    }
    // 注意：蓝色 LED 不在此处更新，由主循环中的独立逻辑控制
}

// ============================================================
// 2. 蜂鸣器硬件实现
// ============================================================

// 蜂鸣器全局变量定义
BuzzerPattern g_buzzer_pattern = BUZ_SILENT;
uint32_t g_buzzer_start_ms = 0;
uint8_t g_buzzer_sub_state = 0;
uint32_t g_buzzer_until_ms = 0;
bool g_buzzer_muted = false;
uint8_t g_takeoff_repeat = 3;
bool g_buzzer_pin_ok = false;   // 蜂鸣器引脚是否可用（buzzerInit 里判定，buzzerSet 会检查）

// 播放一段简单音效（单段固定时长）
static void buzzerPlaySingle(BuzzerPattern pattern, uint32_t duration_ms) {
    if (pattern == BUZ_SILENT) return;
    if (g_buzzer_muted) return;
    g_buzzer_pattern = pattern;
    g_buzzer_sub_state = 0;
    g_buzzer_start_ms = millis();
    g_buzzer_until_ms = g_buzzer_start_ms + duration_ms;
    buzzerSet(true);
}

void buzzerInit() {
    // 蜂鸣器脚同样要先判断：经典 ESP32 的 GPIO34~39 只能输入，驱动无效
    g_buzzer_pin_ok = pinCanOutput(BUZZER_PIN);
    if (!g_buzzer_pin_ok) {
        Serial.printf("[buzzer] 警告：蜂鸣器引脚 %d 在当前芯片上不可用，已跳过（不会发声）\n",
                      (int)(BUZZER_PIN));
        return;
    }
    pinMode(BUZZER_PIN, OUTPUT);
    buzzerSet(false);
}

void buzzerUpdate() {
    uint32_t now = millis();
    
    // 简单单段音效
    if (g_buzzer_pattern == BUZ_SHORT_BEEP || g_buzzer_pattern == BUZ_LONG_BEEP ||
        g_buzzer_pattern == BUZ_POWER_ON || g_buzzer_pattern == BUZ_READY ||
        g_buzzer_pattern == BUZ_MOTOR_TEST) {
        if (now >= g_buzzer_until_ms) {
            buzzerStop();
        }
        return;
    }
    
    // 循环音效：快速滴答（解锁等待）
    if (g_buzzer_pattern == BUZ_QUICK_TICK) {
        uint32_t period = 200;
        bool on = (now % period) < 50;
        buzzerSet(on);
        return;
    }
    
    // 循环音效：急促报警（故障）
    if (g_buzzer_pattern == BUZ_FAST_ALARM) {
        uint32_t period = 160;
        bool on = (now % period) < 80;
        buzzerSet(on);
        return;
    }

    // 电压报警音效
    if (g_buzzer_pattern == BUZ_VOLT_ALERT_SLOW) {
        uint32_t period = 1000;
        bool on = (now % period) < 200;
        buzzerSet(on);
        return;
    }
    if (g_buzzer_pattern == BUZ_VOLT_ALERT_MED) {
        uint32_t period = 500;
        bool on = (now % period) < 100;
        buzzerSet(on);
        return;
    }
    if (g_buzzer_pattern == BUZ_VOLT_ALERT_FAST) {
        uint32_t period = 200;
        bool on = (now % period) < 50;
        buzzerSet(on);
        return;
    }
    
    // 双短鸣
    if (g_buzzer_pattern == BUZ_DOUBLE_BEEP) {
        if (g_buzzer_sub_state == 0) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(false);
                g_buzzer_sub_state = 1;
                g_buzzer_until_ms = now + 100;
            }
        } else if (g_buzzer_sub_state == 1) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(true);
                g_buzzer_sub_state = 2;
                g_buzzer_until_ms = now + 100;
            }
        } else if (g_buzzer_sub_state == 2) {
            if (now >= g_buzzer_until_ms) {
                buzzerStop();
            }
        }
        return;
    }
    
    // 三短鸣
    if (g_buzzer_pattern == BUZ_TRIPLE_BEEP) {
        if (g_buzzer_sub_state == 0) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(false);
                g_buzzer_sub_state = 1;
                g_buzzer_until_ms = now + 100;
            }
        } else if (g_buzzer_sub_state == 1) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(true);
                g_buzzer_sub_state = 2;
                g_buzzer_until_ms = now + 100;
            }
        } else if (g_buzzer_sub_state == 2) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(false);
                g_buzzer_sub_state = 3;
                g_buzzer_until_ms = now + 100;
            }
        } else if (g_buzzer_sub_state == 3) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(true);
                g_buzzer_sub_state = 4;
                g_buzzer_until_ms = now + 100;
            }
        } else if (g_buzzer_sub_state == 4) {
            if (now >= g_buzzer_until_ms) {
                buzzerStop();
            }
        }
        return;
    }
    
    // 紧急停止音效
    if (g_buzzer_pattern == BUZ_KILL) {
        if (g_buzzer_sub_state == 0) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(false);
                g_buzzer_sub_state = 1;
                g_buzzer_until_ms = now + 50;
            }
        } else if (g_buzzer_sub_state == 1) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(true);
                g_buzzer_sub_state = 2;
                g_buzzer_until_ms = now + 100;
            }
        } else if (g_buzzer_sub_state == 2) {
            if (now >= g_buzzer_until_ms) {
                buzzerStop();
            }
        }
        return;
    }
    
    // 起飞音效：重复多次双短鸣
    if (g_buzzer_pattern == BUZ_TAKEOFF) {
        uint8_t round = g_buzzer_sub_state / 3;
        uint8_t phase = g_buzzer_sub_state % 3;
        
        if (round >= g_takeoff_repeat) {
            buzzerStop();
            return;
        }
        
        if (phase == 0) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(false);
                g_buzzer_sub_state++;
                g_buzzer_until_ms = now + 100;
            }
        } else if (phase == 1) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(true);
                g_buzzer_sub_state++;
                g_buzzer_until_ms = now + 100;
            }
        } else if (phase == 2) {
            if (now >= g_buzzer_until_ms) {
                buzzerSet(false);
                if (round + 1 >= g_takeoff_repeat) {
                    buzzerStop();
                } else {
                    g_buzzer_sub_state = (round + 1) * 3;
                    g_buzzer_until_ms = now + 200;
                }
            }
        }
        return;
    }
}

void buzzerPlay(BuzzerPattern pattern) {
    if (g_buzzer_pattern != BUZ_SILENT && pattern != BUZ_KILL) {
        buzzerStop();
    }
    switch (pattern) {
        case BUZ_SHORT_BEEP:
            buzzerPlaySingle(pattern, 100);
            break;
        case BUZ_LONG_BEEP:
            buzzerPlaySingle(pattern, 400);
            break;
        case BUZ_POWER_ON:
            buzzerPlaySingle(pattern, 200);
            break;
        case BUZ_READY:
            buzzerPlaySingle(pattern, 100);
            break;
        case BUZ_MOTOR_TEST:
            buzzerPlaySingle(pattern, 50);
            break;
        case BUZ_DOUBLE_BEEP:
            g_buzzer_pattern = pattern;
            g_buzzer_sub_state = 0;
            g_buzzer_start_ms = millis();
            g_buzzer_until_ms = g_buzzer_start_ms + 100;
            buzzerSet(true);
            break;
        case BUZ_TRIPLE_BEEP:
            g_buzzer_pattern = pattern;
            g_buzzer_sub_state = 0;
            g_buzzer_start_ms = millis();
            g_buzzer_until_ms = g_buzzer_start_ms + 100;
            buzzerSet(true);
            break;
        case BUZ_KILL:
            g_buzzer_pattern = pattern;
            g_buzzer_sub_state = 0;
            g_buzzer_start_ms = millis();
            g_buzzer_until_ms = g_buzzer_start_ms + 100;
            buzzerSet(true);
            break;
        case BUZ_TAKEOFF:
            g_buzzer_pattern = pattern;
            g_buzzer_sub_state = 0;
            g_buzzer_start_ms = millis();
            g_buzzer_until_ms = g_buzzer_start_ms + 100;
            buzzerSet(true);
            break;
        case BUZ_QUICK_TICK:
        case BUZ_FAST_ALARM:
        case BUZ_VOLT_ALERT_SLOW:
        case BUZ_VOLT_ALERT_MED:
        case BUZ_VOLT_ALERT_FAST:
            buzzerStop();
            g_buzzer_pattern = pattern;
            break;
        default:
            break;
    }
}

void setBuzzerMute(bool mute) {
    g_buzzer_muted = mute;
    if (mute) {
        buzzerStop();
    }
}

bool isBuzzerMuted() {
    return g_buzzer_muted;
}

void setTakeoffRepeat(uint8_t times) {
    if (times < 1) times = 1;
    if (times > 10) times = 10;
    g_takeoff_repeat = times;
}

uint8_t getTakeoffRepeat() {
    return g_takeoff_repeat;
}

void buzzerStopLoop() {
    if (g_buzzer_pattern == BUZ_QUICK_TICK || g_buzzer_pattern == BUZ_FAST_ALARM ||
        g_buzzer_pattern == BUZ_VOLT_ALERT_SLOW || g_buzzer_pattern == BUZ_VOLT_ALERT_MED ||
        g_buzzer_pattern == BUZ_VOLT_ALERT_FAST) {
        buzzerStop();
    }
}

// ============================================================
// 3. 电机驱动实现
// ============================================================
// 电机相关全局变量（已在 drone_types.h 中声明为 extern）
float g_motor_last[4] = {0,0,0,0};
MotorTestState g_motor_test = {false,0,0.0f,0};
portMUX_TYPE g_motorTestMux = portMUX_INITIALIZER_UNLOCKED;
bool g_motor_fault = false;
static bool g_motors_ok = false;   // 电机引脚是否成功挂上 LEDC（motorInit 里判定，motorWriteNorm 会检查）

/**
 * @brief 查询电机输出是否可用（供 cli/网页诊断显示）
 *
 * 因为 g_motors_ok 是本文件的 static，而 cli.ino 在它之前拼接编译，所以用访问器暴露。
 */
bool motorsOutputReady() { return g_motors_ok; }

// 电机测试状态变量（已在主文件中定义，但需要访问，此处不定义）
// 注意：g_motor_test, g_motorTestMux 等变量仍在主文件中，因为电机测试状态与主逻辑紧密相关。
// 我们只将底层硬件操作函数移到这里。

// ============================================================
// 3. 电机驱动实现（完整）
// ============================================================

/**
 * @brief 把四路电机脚强行拉低（关断 MOSFET）
 *
 * 为什么需要它：MOSFET 的栅极靠引脚电平决定通断。ESP32 复位后引脚是「输入/高阻」，
 * 如果板上的栅极电阻没有下拉，栅极会浮空到阈值附近，管子进入线性区 —— 表现就是
 * **飞控还没跑起来、甚至上锁状态下电机自己缓慢转**。
 * 所以在 LEDC 绑定之前、以及任何绑定失败的路径上，都先把引脚配成输出并写低。
 */
static void motorPinsForceLow() {
    const int pins[4] = {(int)kMotor0Pin, (int)kMotor1Pin, (int)kMotor2Pin, (int)kMotor3Pin};
    for (int i = 0; i < 4; i++) {
        if (!pinCanOutput(pins[i])) continue;
        pinMode(pins[i], OUTPUT);
        digitalWrite(pins[i], LOW);
    }
}

bool motorInit() {
#if !kEnableMotorOutputs
    // 调试期：完全不碰电机引脚（新板引脚未确认时避免误驱动其他功能脚）
    g_motors_ok = false;
    Serial.println("[motor] 电机输出已关闭（config.h 中 kEnableMotorOutputs=0）");
    return true;
#else
    // 先无条件把栅极拉到低电平，防止上电瞬间浮空误导通（详见函数注释）
    motorPinsForceLow();
    if (!pinCanOutput(kMotor0Pin) || !pinCanOutput(kMotor1Pin) ||
        !pinCanOutput(kMotor2Pin) || !pinCanOutput(kMotor3Pin)) {
        Serial.printf("[motor] 错误：电机引脚 %d/%d/%d/%d 在当前芯片上不可用，拒绝初始化\n",
                      (int)(kMotor0Pin), (int)(kMotor1Pin), (int)(kMotor2Pin), (int)(kMotor3Pin));
        g_motors_ok = false;
        return false;
    }
    bool ok0 = ledcAttachChannel(kMotor0Pin, kPwmFreqHz, kPwmResolutionBits, 0);
    bool ok1 = ledcAttachChannel(kMotor1Pin, kPwmFreqHz, kPwmResolutionBits, 1);
    bool ok2 = ledcAttachChannel(kMotor2Pin, kPwmFreqHz, kPwmResolutionBits, 2);
    bool ok3 = ledcAttachChannel(kMotor3Pin, kPwmFreqHz, kPwmResolutionBits, 3);
    Serial.printf("LEDC attach: %d %d %d %d\n", ok0, ok1, ok2, ok3);
    g_motors_ok = ok0 && ok1 && ok2 && ok3;
    ledcWrite(kMotor0Pin, 0);
    ledcWrite(kMotor1Pin, 0);
    ledcWrite(kMotor2Pin, 0);
    ledcWrite(kMotor3Pin, 0);
    if (!g_motors_ok) {
        // 有一路没绑上：仍然把能控的脚压到低电平，剩下的只能靠板上下拉
        motorPinsForceLow();
        Serial.println("[motor] 错误：LEDC 绑定失败，电机输出已禁用（检查引脚是否被别的外设占用）");
    }
    return g_motors_ok;
#endif
}

static void motorWriteNorm(int pin, float u) {
    if (!g_motors_ok) return;   // 电机输出被关闭或初始化失败时，不写任何引脚
    const float uu = clampf(u, 0.0f, 1.0f);
    const uint32_t duty = (uint32_t)lrintf(uu * (float)kPwmMaxDuty);
    ledcWrite(pin, duty);
}

void motorsWriteAll(float m0, float m1, float m2, float m3) {
    g_motor_last[0] = m0; g_motor_last[1] = m1; g_motor_last[2] = m2; g_motor_last[3] = m3;
    motorWriteNorm(kMotor0Pin, m0);
    motorWriteNorm(kMotor1Pin, m1);
    motorWriteNorm(kMotor2Pin, m2);
    motorWriteNorm(kMotor3Pin, m3);
}

void stopMotorTest() {
    bool was_active;
    portENTER_CRITICAL(&g_motorTestMux);
    was_active = g_motor_test.active;
    g_motor_test.active = false;
    g_motor_test.throttle = 0.0f;
    g_motor_test.until_ms = 0;
    portEXIT_CRITICAL(&g_motorTestMux);
    if (was_active) {
        buzzerPlay(BUZ_MOTOR_TEST);
    }
}

bool startMotorTest(uint8_t index, float throttle, uint32_t duration_ms) {
    if (index > 3) return false;
    const float thr = clampf(throttle, 0.0f, kMotorTestMaxThrottle);
    if (thr <= 0.0f) { stopMotorTest(); return false; }
    const uint32_t dur = clampu32(duration_ms, kMotorTestMinMs, kMotorTestMaxMs);
    const uint32_t until_ms = millis() + dur;
    portENTER_CRITICAL(&g_motorTestMux);
    g_motor_test.active = true;
    g_motor_test.index = index;
    g_motor_test.throttle = thr;
    g_motor_test.until_ms = until_ms;
    portEXIT_CRITICAL(&g_motorTestMux);
    buzzerPlay(BUZ_MOTOR_TEST);
    return true;
}

bool getMotorTestState(MotorTestState *out) {
    if (out == nullptr) return false;
    portENTER_CRITICAL(&g_motorTestMux);
    *out = g_motor_test;
    portEXIT_CRITICAL(&g_motorTestMux);
    return out->active;
}

// ============================================================
// 4. IMU 类方法实现
// ============================================================

// MadgwickImu 类方法
void MadgwickImu::begin(float beta) {
    beta_ = beta;
    q0_ = 1.0f;
    q1_ = 0.0f;
    q2_ = 0.0f;
    q3_ = 0.0f;
}

void MadgwickImu::setBeta(float beta) {
    if (beta > 0.0f) beta_ = beta;
}

void MadgwickImu::update(float gx_rads, float gy_rads, float gz_rads,
                         float ax, float ay, float az, float dt) {
    float q0 = q0_;
    float q1 = q1_;
    float q2 = q2_;
    float q3 = q3_;
    const float norm_a = sqrtf(ax * ax + ay * ay + az * az);
    if (norm_a < 1e-6f) {
        integrateGyroOnly(gx_rads, gy_rads, gz_rads, dt);
        return;
    }
    ax /= norm_a; ay /= norm_a; az /= norm_a;
    const float f1 = 2.0f * (q1 * q3 - q0 * q2) - ax;
    const float f2 = 2.0f * (q0 * q1 + q2 * q3) - ay;
    const float f3 = 2.0f * (0.5f - q1 * q1 - q2 * q2) - az;
    const float j_11or24 = -2.0f * q2;
    const float j_12or23 = 2.0f * q3;
    const float j_13or22 = -2.0f * q0;
    const float j_14or21 = 2.0f * q1;
    const float j_32 = 2.0f * j_14or21;
    const float j_33 = 2.0f * j_11or24;
    float s0 = j_11or24 * f1 + j_14or21 * f2;
    float s1 = j_12or23 * f1 - j_13or22 * f2 - j_32 * f3;
    float s2 = j_13or22 * f1 + j_12or23 * f2 + j_33 * f3;
    float s3 = j_14or21 * f1 - j_11or24 * f2;
    const float norm_s = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (norm_s > 1e-6f) {
        s0 /= norm_s; s1 /= norm_s; s2 /= norm_s; s3 /= norm_s;
    }
    const float qDot0 = 0.5f * (-q1 * gx_rads - q2 * gy_rads - q3 * gz_rads) - beta_ * s0;
    const float qDot1 = 0.5f * ( q0 * gx_rads + q2 * gz_rads - q3 * gy_rads) - beta_ * s1;
    const float qDot2 = 0.5f * ( q0 * gy_rads - q1 * gz_rads + q3 * gx_rads) - beta_ * s2;
    const float qDot3 = 0.5f * ( q0 * gz_rads + q1 * gy_rads - q2 * gx_rads) - beta_ * s3;
    q0 += qDot0 * dt; q1 += qDot1 * dt; q2 += qDot2 * dt; q3 += qDot3 * dt;
    const float norm_q = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm_q > 1e-6f) {
        q0 /= norm_q; q1 /= norm_q; q2 /= norm_q; q3 /= norm_q;
    }
    q0_ = q0; q1_ = q1; q2_ = q2; q3_ = q3;
}

void MadgwickImu::getEulerDeg(float *roll_deg, float *pitch_deg, float *yaw_deg) const {
    const float q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;
    const float roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    const float sinp = 2.0f * (q0 * q2 - q3 * q1);
    float pitch = 0.0f;
    if (fabsf(sinp) >= 1.0f) pitch = copysignf((float)M_PI / 2.0f, sinp);
    else pitch = asinf(sinp);
    const float yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
    *roll_deg = roll * 180.0f / (float)M_PI;
    *pitch_deg = pitch * 180.0f / (float)M_PI;
    *yaw_deg = yaw * 180.0f / (float)M_PI;
}

void MadgwickImu::setEulerDeg(float roll_deg, float pitch_deg, float yaw_deg) {
    const float roll = roll_deg * (float)M_PI / 180.0f;
    const float pitch = pitch_deg * (float)M_PI / 180.0f;
    const float yaw = yaw_deg * (float)M_PI / 180.0f;
    setEulerRad(roll, pitch, yaw);
}

void MadgwickImu::setEulerRad(float roll, float pitch, float yaw) {
    const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    const float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
    q0_ = cr * cp * cy + sr * sp * sy;
    q1_ = sr * cp * cy - cr * sp * sy;
    q2_ = cr * sp * cy + sr * cp * sy;
    q3_ = cr * cp * sy - sr * sp * cy;
}

void MadgwickImu::integrateGyroOnly(float gx_rads, float gy_rads, float gz_rads, float dt) {
    float q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;
    const float qDot0 = 0.5f * (-q1 * gx_rads - q2 * gy_rads - q3 * gz_rads);
    const float qDot1 = 0.5f * ( q0 * gx_rads + q2 * gz_rads - q3 * gy_rads);
    const float qDot2 = 0.5f * ( q0 * gy_rads - q1 * gz_rads + q3 * gx_rads);
    const float qDot3 = 0.5f * ( q0 * gz_rads + q1 * gy_rads - q2 * gx_rads);
    q0 += qDot0 * dt; q1 += qDot1 * dt; q2 += qDot2 * dt; q3 += qDot3 * dt;
    const float norm_q = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm_q > 1e-6f) {
        q0 /= norm_q; q1 /= norm_q; q2 /= norm_q; q3 /= norm_q;
    }
    q0_ = q0; q1_ = q1; q2_ = q2; q3_ = q3;
}

// MahonyImu 类方法
void MahonyImu::begin(float kp, float ki) {
    kp_ = kp; ki_ = ki; reset();
}

void MahonyImu::reset() {
    q0_ = 1.0f; q1_ = 0.0f; q2_ = 0.0f; q3_ = 0.0f;
    integral_fb_x_ = 0.0f; integral_fb_y_ = 0.0f; integral_fb_z_ = 0.0f;
}

void MahonyImu::setGains(float kp, float ki) {
    kp_ = kp; ki_ = ki;
}

void MahonyImu::setIntegralLimitRads(float limit_rads) {
    integral_limit_rads_ = fabsf(limit_rads);
}

void MahonyImu::setSpinRateLimitDps(float limit_dps) {
    spin_rate_limit_rads_ = fabsf(limit_dps) * (float)M_PI / 180.0f;
}

void MahonyImu::update(float gx_rads, float gy_rads, float gz_rads,
                       float ax, float ay, float az,
                       float dt, float acc_trust) {
    if (dt <= 0.0f) return;
    float q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;
    float ex = 0.0f, ey = 0.0f, ez = 0.0f;
    const float norm_a = sqrtf(ax * ax + ay * ay + az * az);
    const float trust = clampf(acc_trust, 0.0f, 1.0f);
    const bool acc_ok = (norm_a > 1e-6f) && (trust > 0.0f);
    if (acc_ok) {
        ax /= norm_a; ay /= norm_a; az /= norm_a;
        const float vx = 2.0f * (q1 * q3 - q0 * q2);
        const float vy = 2.0f * (q0 * q1 + q2 * q3);
        const float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        ex = (ay * vz - az * vy);
        ey = (az * vx - ax * vz);
        ez = (ax * vy - ay * vx);
        ex *= trust; ey *= trust; ez *= trust;
        if (ki_ > 0.0f) {
            const float gyro_mag = sqrtf(gx_rads * gx_rads + gy_rads * gy_rads + gz_rads * gz_rads);
            const bool spin_ok = (spin_rate_limit_rads_ <= 0.0f) || (gyro_mag <= spin_rate_limit_rads_);
            if (spin_ok) {
                integral_fb_x_ += ki_ * ex * dt;
                integral_fb_y_ += ki_ * ey * dt;
                integral_fb_z_ += ki_ * ez * dt;
                if (integral_limit_rads_ > 0.0f) {
                    integral_fb_x_ = clampf(integral_fb_x_, -integral_limit_rads_, integral_limit_rads_);
                    integral_fb_y_ = clampf(integral_fb_y_, -integral_limit_rads_, integral_limit_rads_);
                    integral_fb_z_ = clampf(integral_fb_z_, -integral_limit_rads_, integral_limit_rads_);
                }
            }
        }
    }
    const float gx = gx_rads + kp_ * ex + integral_fb_x_;
    const float gy = gy_rads + kp_ * ey + integral_fb_y_;
    const float gz = gz_rads + kp_ * ez + integral_fb_z_;
    const float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    const float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    const float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    const float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);
    q0 += qDot0 * dt; q1 += qDot1 * dt; q2 += qDot2 * dt; q3 += qDot3 * dt;
    const float norm_q = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm_q > 1e-6f) {
        q0 /= norm_q; q1 /= norm_q; q2 /= norm_q; q3 /= norm_q;
    }
    q0_ = q0; q1_ = q1; q2_ = q2; q3_ = q3;
}

void MahonyImu::getEulerDeg(float *roll_deg, float *pitch_deg, float *yaw_deg) const {
    const float q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;
    const float roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    const float sinp = 2.0f * (q0 * q2 - q3 * q1);
    float pitch = 0.0f;
    if (fabsf(sinp) >= 1.0f) pitch = copysignf((float)M_PI / 2.0f, sinp);
    else pitch = asinf(sinp);
    const float yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
    *roll_deg = roll * 180.0f / (float)M_PI;
    *pitch_deg = pitch * 180.0f / (float)M_PI;
    *yaw_deg = yaw * 180.0f / (float)M_PI;
}

void MahonyImu::setEulerDeg(float roll_deg, float pitch_deg, float yaw_deg) {
    const float roll = roll_deg * (float)M_PI / 180.0f;
    const float pitch = pitch_deg * (float)M_PI / 180.0f;
    const float yaw = yaw_deg * (float)M_PI / 180.0f;
    setEulerRad(roll, pitch, yaw);
}

void MahonyImu::setEulerRad(float roll, float pitch, float yaw) {
    const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    const float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
    q0_ = cr * cp * cy + sr * sp * sy;
    q1_ = sr * cp * cy - cr * sp * sy;
    q2_ = cr * sp * cy + sr * cp * sy;
    q3_ = cr * cp * sy - sr * sp * cy;
}

// ============================================================
// IMU 轴映射：初值取编译期宏（指纹未知时的兜底），探测成功后由
// imuApplyAxisMap() 按「总线 + 芯片指纹」覆盖，避免插错座就反向。
// ============================================================
ImuAxisMap g_imuAxis = { kImuSwapXY, kImuFlipX, kImuFlipY, kImuFlipZ, false };

static uint8_t s_imu_who = 0;   // 最近一次探测到的 WHO_AM_I

bool imuApplyAxisMap(uint8_t who, bool from_spi) {
    if (!from_spi) {
        // I2C 排母 = 6050 专用座：一律按 6050 系处理（swap only）
        g_imuAxis = { true, false, false, false, false };
        Serial.printf("IMU axis map: I2C 6050-family (WHO=0x%02X) -> swap only\n", who);
        return true;
    }
    if (who == 0x70 || who == 0x71 || who == 0x73 || who == 0x74) {
        // SPI 座 + 6500 系指纹 = 真 6500/9250/9255：swap + flipX + flipY（加速度绕 Z 180°）
        g_imuAxis = { true, true, true, false, false };
        Serial.printf("IMU axis map: SPI 6500-family (WHO=0x%02X) -> swap + flipX + flipY\n", who);
        return true;
    }
    Serial.printf("IMU axis map: SPI 未知指纹 0x%02X，保留编译期默认值\n", who);
    return false;
}

// Mpu6050 类方法
bool Mpu6050::begin() {
    Wire.begin(kI2cSda, kI2cScl, 400000);
    if (!writeReg(0x6B, 0x00)) return false;
    if (!writeReg(0x1A, 0x03)) return false;
    if (!writeReg(0x1B, 0x18)) return false;
    if (!writeReg(0x1C, 0x10)) return false;
    delay(50);
    return true;
}

void Mpu6050::calibrateGyro(uint16_t samples, uint16_t delay_ms) {
    float sumx = 0, sumy = 0, sumz = 0;
    for (uint16_t i = 0; i < samples; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        if (readRaw(&ax, &ay, &az, &gx, &gy, &gz)) {
            const float scale = 2000.0f / 32768.0f;
            sumx += gx * scale; sumy += gy * scale; sumz += gz * scale;
        }
        delay(delay_ms);
    }
    gyro_bias_x_ = sumx / samples;
    gyro_bias_y_ = sumy / samples;
    gyro_bias_z_ = sumz / samples;
}

bool Mpu6050::read(ImuSample *out) {
    int16_t ax, ay, az, gx, gy, gz;
    if (!readRaw(&ax, &ay, &az, &gx, &gy, &gz)) return false;
    // 同 Mpu6500::read：六轴原始值全 0 是「没有芯片在应答」，不是有效样本。
    if (ax == 0 && ay == 0 && az == 0 && gx == 0 && gy == 0 && gz == 0) return false;
    const float a_scale = 8.0f / 32768.0f;
    const float g_scale = 2000.0f / 32768.0f;
    float ax_g = ax * a_scale, ay_g = ay * a_scale, az_g = az * a_scale;
    float gx_dps = gx * g_scale - gyro_bias_x_;
    float gy_dps = gy * g_scale - gyro_bias_y_;
    float gz_dps = gz * g_scale - gyro_bias_z_;
    if (g_imuAxis.swap_xy) {
        float t_a = ax_g; ax_g = ay_g; ay_g = t_a;   // 加速度是矢量：T·v
        float t_g = gx_dps; gx_dps = gy_dps; gy_dps = t_g;
        gx_dps = -gx_dps; gy_dps = -gy_dps;          // 角速度是伪矢量：det(T)·T·ω，swap 的 det=-1
    }
    if (g_imuAxis.flip_x) { ax_g = -ax_g; gx_dps = -gx_dps; }
    if (g_imuAxis.flip_y) { ay_g = -ay_g; gy_dps = -gy_dps; }
    if (g_imuAxis.flip_z) { az_g = -az_g; gz_dps = -gz_dps; }
    if (g_imuAxis.flip_gz) { gz_dps = -gz_dps; }
    out->ax_g = ax_g; out->ay_g = ay_g; out->az_g = az_g;
    out->gx_dps = gx_dps; out->gy_dps = gy_dps; out->gz_dps = gz_dps;
    return true;
}

bool Mpu6050::writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(kMpuAddr);
    Wire.write(reg); Wire.write(val);
    return Wire.endTransmission(true) == 0;
}

bool Mpu6050::readRaw(int16_t *ax, int16_t *ay, int16_t *az,
                      int16_t *gx, int16_t *gy, int16_t *gz) {
    Wire.beginTransmission(kMpuAddr);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    const uint8_t n = Wire.requestFrom((int)kMpuAddr, 14, (int)true);
    if (n != 14) return false;
    *ax = (int16_t)((Wire.read() << 8) | Wire.read());
    *ay = (int16_t)((Wire.read() << 8) | Wire.read());
    *az = (int16_t)((Wire.read() << 8) | Wire.read());
    Wire.read(); Wire.read(); // skip temp
    *gx = (int16_t)((Wire.read() << 8) | Wire.read());
    *gy = (int16_t)((Wire.read() << 8) | Wire.read());
    *gz = (int16_t)((Wire.read() << 8) | Wire.read());
    return true;
}

// Mpu6500 类方法
bool Mpu6500::begin() {
    delay(10);
    // WHO_AM_I 判据必须与 testMpu6500() 一致：0x70=MPU6500、0x71=MPU9250、
    // 0x73=MPU9255。以前这里只认 0x70，导致「探测到了 9250 却 begin 失败」，
    // 结果 g_imu_ok 仍为 false、姿态全 0、连电机测试都不动。
    const uint8_t who = readReg(0x75);
    if (who != 0x70 && who != 0x71 && who != 0x73) return false;
    Serial.printf("MPU6500 WHO_AM_I=0x%02X\n", who);
    writeReg(0x6B, 0x00);
    delay(10);
    writeReg(0x1B, 0x18);
    writeReg(0x1C, 0x10);
    writeReg(0x1A, 0x03);
    // 下面两条是"加速度恒为 0"的保险：
    //   0x6A bit4 = I2C_IF_DIS：MPU9250 在 SPI 模式下应当置 1 关闭 I2C 从接口，
    //     否则部分批次/克隆片会出现寄存器访问异常（陀螺正常、加速度全 0）。
    //   0x6C = PWR_MGMT_2：bit3~5 是"禁止加速度 X/Y/Z 轴"，出厂虽是 0，
    //     但若被上一位使用者的固件改过（掉电不清），加速度就会一直是 0。
    writeReg(0x6A, 0x10);
    writeReg(0x6C, 0x00);
    writeReg(0x1D, 0x03);   // ACCEL_CONFIG2：DLPF 41 Hz，抑制电机振动混叠
    delay(10);
    gyro_bias_x_ = gyro_bias_y_ = gyro_bias_z_ = 0.0f;
    return true;
}

void Mpu6500::calibrateGyro(uint16_t samples, uint16_t delay_ms) {
    float sumx = 0, sumy = 0, sumz = 0;
    uint16_t valid = 0;
    const float scale = 2000.0f / 32768.0f;
    float raw_min = 1e9f, raw_max = -1e9f;   // 记录零偏的极值，用来判断"芯片是不是死的"
    for (uint16_t i = 0; i < samples; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        if (readRaw(&ax, &ay, &az, &gx, &gy, &gz)) {
            const float gxf = gx * scale, gyf = gy * scale, gzf = gz * scale;
            sumx += gxf; sumy += gyf; sumz += gzf;
            const float mag = fabsf(gxf) + fabsf(gyf) + fabsf(gzf);
            if (mag < raw_min) raw_min = mag;
            if (mag > raw_max) raw_max = mag;
            valid++;
        }
        delay(delay_ms);
    }
    // 关键修正：以前无论读到几个样本都除以 samples，读失败时零偏会被系统性拉小；
    // 现在只除以真正读到的样本数，一个都没读到就保留旧零偏。
    if (valid < (samples / 2)) {
        Serial.printf("[imu] 陀螺校准失败：%u/%u 个样本有效（SPI 读取异常？），保留原零偏 %.3f %.3f %.3f °/s\n",
                      (unsigned)valid, (unsigned)samples, gyro_bias_x_, gyro_bias_y_, gyro_bias_z_);
        return;
    }
    const float bx = sumx / valid, by = sumy / valid, bz = sumz / valid;
    // 合理性检查：静止时陀螺零偏一般 < 20 °/s。超过 100 °/s 说明校准时飞机在动
    // （或者芯片根本没在输出真实数据），这时套用零偏会把正常角速度全部抵消掉，
    // 表现就是「校准完不管怎么动，角速度都显示 0」。
    if (fabsf(bx) > 100.0f || fabsf(by) > 100.0f || fabsf(bz) > 100.0f) {
        Serial.printf("[imu] 陀螺校准被拒：零偏 %.2f %.2f %.2f °/s 明显不合理（校准时请保持完全静止、垫平），已保留原零偏\n",
                      bx, by, bz);
        return;
    }
    if (raw_max < 0.02f) {
        Serial.println(F("[imu] ⚠ 校准时陀螺原始值恒为 0：芯片可能已进入异常状态，请断电重启或执行 imu reset"));
    }
    gyro_bias_x_ = bx; gyro_bias_y_ = by; gyro_bias_z_ = bz;
    Serial.printf("[imu] 陀螺零偏已更新：%+.3f %+.3f %+.3f °/s（%u/%u 样本，静止波动 %.3f °/s）\n",
                  gyro_bias_x_, gyro_bias_y_, gyro_bias_z_,
                  (unsigned)valid, (unsigned)samples, raw_max - raw_min);
}

bool Mpu6500::read(ImuSample *out) {
    int16_t ax, ay, az, gx, gy, gz;
    if (!readRaw(&ax, &ay, &az, &gx, &gy, &gz)) return false;
    // 六个原始字全 0 ⇒ 总线上没有东西在回数据（MISO 被 detach/拉低、芯片掉电或在睡眠）。
    // 静止时三轴加速度至少有一个轴是 ~1 g（几千个 LSB），六轴同时精确为 0 物理上不可能。
    // 以前全 0 也返回 true：g_imu_last_ok_ms 被刷新，于是「IMU 数据 xx ms 前更新 ✓」和
    // 「2 s 无新样本才自动重连」全部误判为正常，姿态却靠纯陀螺积分继续漂。
    // 注意 calibrateGyro() 直接调 readRaw()，不受这里影响。
    if (ax == 0 && ay == 0 && az == 0 && gx == 0 && gy == 0 && gz == 0) return false;
    const float a_scale = 8.0f / 32768.0f;
    const float g_scale = 2000.0f / 32768.0f;
    float ax_g = ax * a_scale, ay_g = ay * a_scale, az_g = az * a_scale;
    float gx_dps = gx * g_scale - gyro_bias_x_;
    float gy_dps = gy * g_scale - gyro_bias_y_;
    float gz_dps = gz * g_scale - gyro_bias_z_;
    if (g_imuAxis.swap_xy) {
        float t_a = ax_g; ax_g = ay_g; ay_g = t_a;   // 加速度是矢量：T·v
        float t_g = gx_dps; gx_dps = gy_dps; gy_dps = t_g;
        gx_dps = -gx_dps; gy_dps = -gy_dps;          // 角速度是伪矢量：det(T)·T·ω
    }
    if (g_imuAxis.flip_x) { ax_g = -ax_g; gx_dps = -gx_dps; }
    if (g_imuAxis.flip_y) { ay_g = -ay_g; gy_dps = -gy_dps; }
    if (g_imuAxis.flip_z) { az_g = -az_g; gz_dps = -gz_dps; }
    if (g_imuAxis.flip_gz) { gz_dps = -gz_dps; }
    out->ax_g = ax_g; out->ay_g = ay_g; out->az_g = az_g;
    out->gx_dps = gx_dps; out->gy_dps = gy_dps; out->gz_dps = gz_dps;
    return true;
}

bool Mpu6500::initSpiPins() {
    // 引脚合法性先查：SPI.begin()/digitalWrite() 都不校验引脚存在性，
    // 拿 Flash 脚或越界脚去初始化会直接让 CPU 取不到指令 → 看门狗复位。
    if (!pinExists(kSpiClk) || !pinExists(kSpiMiso) || !pinExists(kSpiMosi) || !pinExists(kSpiCs) ||
        pinIsSystemBus(kSpiClk) || pinIsSystemBus(kSpiMiso) || pinIsSystemBus(kSpiMosi) ||
        pinIsSystemBus(kSpiCs)) {
        Serial.printf("[imu] 错误：SPI 引脚 SCK=%d MISO=%d MOSI=%d CS=%d 在当前芯片上不可用，跳过 SPI 探测\n",
                      (int)(kSpiClk), (int)(kSpiMiso), (int)(kSpiMosi), (int)(kSpiCs));
        return false;
    }
    SPI.begin(kSpiClk, kSpiMiso, kSpiMosi, kSpiCs);
    pinMode(kSpiCs, OUTPUT);
    digitalWrite(kSpiCs, HIGH);
    return true;
}

/** 供传感器层判断：IMU 是否占用了全局 SPI 对象（光流要复用它时会冲突） */
bool imuUsesSpiBus() { return g_imu.usesSpi(); }

/**
 * @brief 运行时重新初始化 IMU（CLI `imu reset`）
 *
 * 为什么需要：MPU9250/克隆片偶尔会进入"寄存器还能读、数据恒为 0"的异常态
 * （供电瞬断、SPI 时序被光流模块干扰、上一版固件写坏了 PWR_MGMT_2 都可能触发）。
 * 以前只能断电重启；现在可以现场重写一遍配置寄存器 + 重新做静止零偏校准。
 */
bool imuReinit() {
    Serial.println(F("[imu] 重新初始化：重写配置寄存器并重做静止零偏校准（保持机体完全静止）…"));
    const bool ok = g_imu.begin();
    if (!ok) {
        Serial.println(F("[imu] 重新初始化失败：IMU 仍无应答"));
        Serial.println(F("[imu]   先执行 imu raw 看 MISO 空闲电平与寄存器值：全 0x00 = 模块没供电/没插到底，全 0xFF = MISO 悬空"));
        Serial.println(F("[imu]   排查顺序：模块是否插到底 → 3V3 与 GND 是否有电 → CS(5)/SCK(18)/MISO(19)/MOSI(23) 是否虚焊"));
        setStatusMsg("IMU REINIT FAIL");
        // 失败后彻底停转：此时姿态数据不可信，任何输出都是盲飞
        motorsWriteAll(0.0f, 0.0f, 0.0f, 0.0f);
        return false;
    }
    g_imu.calibrateGyro(500, 2);      // 阻塞约 1 秒
    g_loop_timing_reset = true;       // 重同步控制时基，避免误报 DT_LIMIT
    Serial.println(F("[imu] 重新初始化完成，可执行 imu 查看数据是否恢复正常"));
    setStatusMsg("IMU REINIT OK");
    return true;
}

uint8_t Mpu6500::readReg(uint8_t reg) {
    digitalWrite(kSpiCs, LOW);
    SPI.transfer(reg | 0x80);
    uint8_t val = SPI.transfer(0x00);
    digitalWrite(kSpiCs, HIGH);
    return val;
}

void Mpu6500::writeReg(uint8_t reg, uint8_t val) {
    digitalWrite(kSpiCs, LOW);
    SPI.transfer(reg & 0x7F);
    SPI.transfer(val);
    digitalWrite(kSpiCs, HIGH);
}

bool Mpu6500::readRaw(int16_t *ax, int16_t *ay, int16_t *az,
                      int16_t *gx, int16_t *gy, int16_t *gz) {
    digitalWrite(kSpiCs, LOW);
    SPI.transfer(0x3B | 0x80);
    uint8_t data[14];
    for (int i = 0; i < 14; i++) data[i] = SPI.transfer(0x00);
    digitalWrite(kSpiCs, HIGH);
    *ax = (int16_t)((data[0] << 8) | data[1]);
    *ay = (int16_t)((data[2] << 8) | data[3]);
    *az = (int16_t)((data[4] << 8) | data[5]);
    *gx = (int16_t)((data[8] << 8) | data[9]);
    *gy = (int16_t)((data[10] << 8) | data[11]);
    *gz = (int16_t)((data[12] << 8) | data[13]);
    return true;
}

/**
 * @brief 转储 MPU6500/9250 的关键寄存器与原始读数
 *
 * 为什么需要它：当"姿态一直漂、加速度恒为 0"时，只看换算后的 g 值无法区分是
 * ① 芯片把加速度轴禁用了（PWR_MGMT_2）、② 还在睡眠（PWR_MGMT_1）、
 * ③ SPI 突发读取有问题（单独读 6 字节仍为 0）、④ 芯片根本是别的型号。
 * 这里把配置寄存器与原始 int16 一起打出来，一次就能定位。
 */
void Mpu6500::dumpRegs() {
    const uint8_t who = readReg(0x75);
    const uint8_t pwr1 = readReg(0x6B);
    const uint8_t pwr2 = readReg(0x6C);
    const uint8_t ifcfg = readReg(0x6A);
    const uint8_t gcfg = readReg(0x1B);
    const uint8_t acfg = readReg(0x1C);
    const uint8_t acfg2 = readReg(0x1D);
    const uint8_t dlpf = readReg(0x1A);

    Serial.println(F("──────── IMU 寄存器转储 ────────"));
    Serial.printf("WHO_AM_I=0x%02X（0x70/0x71=MPU6500/9250）\n", who);
    Serial.printf("PWR_MGMT_1=0x%02X（bit6=1 表示还在睡眠）PWR_MGMT_2=0x%02X（bit3~5=1 表示禁用加速度轴）\n",
                  pwr1, pwr2);
    Serial.printf("USER_CTRL=0x%02X（bit4=1 表示 I2C 从接口已关闭）GYRO_CONFIG=0x%02X ACCEL_CONFIG=0x%02X\n",
                  ifcfg, gcfg, acfg);
    Serial.printf("ACCEL_CONFIG2=0x%02X CONFIG=0x%02X\n", acfg2, dlpf);

    // MISO 空闲电平 + WHO_AM_I 连读：用来区分「芯片没插好（MISO 悬空 ≈1）」
    // 和「芯片没供电 / 总线上没器件在驱动（MISO 被拉低 ≈0）」。
    pinMode(kSpiMiso, INPUT);
    const int miso_level = digitalRead(kSpiMiso);
    int who_nonzero = 0;
    uint8_t who_last = 0;
    for (int i = 0; i < 8; i++) {
        who_last = readReg(0x75);
        if (who_last != 0x00 && who_last != 0xFF) who_nonzero++;
    }
    Serial.printf("MISO 空闲电平=%d（1=悬空/未插，0=被拉低）  WHO_AM_I 连读 8 次：%d 次有效（末次 0x%02X）\n",
                  miso_level, who_nonzero, who_last);
    if (who == 0x00) {
        Serial.println(F("⚠ 所有寄存器都读成 0x00：SPI 上没有任何器件在驱动 MISO（模块没供电 / 没插到底 / CS 没接上）"));
        Serial.println(F("   这不是配置问题：imu reset 也一定失败，先查 3V3 与模块插座，或换一块 IMU 模块"));
    } else if (who == 0xFF) {
        Serial.println(F("⚠ 所有寄存器都读成 0xFF：MISO 悬空（模块没插 / 3V3 没供电 / CS 线断了）"));
    }
    if (pwr2 & 0x38) {
        Serial.println(F("⚠ PWR_MGMT_2 的 bit3~5 非 0：加速度至少有 1 个轴被禁用，这就是读数为 0 的原因"));
    }
    if (pwr1 & 0x40) {
        Serial.println(F("⚠ PWR_MGMT_1 的 bit6=1：芯片仍在睡眠，读到的数据都是旧的/0"));
    }

    int16_t ax, ay, az, gx, gy, gz;
    readRaw(&ax, &ay, &az, &gx, &gy, &gz);
    Serial.printf("突发读 0x3B：ax=%d ay=%d az=%d  gx=%d gy=%d gz=%d\n", ax, ay, az, gx, gy, gz);

    // 再单独读一次 0x3B..0x40（只取加速度 6 字节），排除突发长度问题
    digitalWrite(kSpiCs, LOW);
    SPI.transfer(0x3B | 0x80);
    uint8_t b[6];
    for (int i = 0; i < 6; i++) b[i] = SPI.transfer(0x00);
    digitalWrite(kSpiCs, HIGH);
    Serial.printf("单读 0x3B..0x40：%02X %02X %02X %02X %02X %02X\n", b[0], b[1], b[2], b[3], b[4], b[5]);

    Serial.printf("陀螺零偏：%+.3f %+.3f %+.3f °/s（calibrateGyro 的结果）\n",
                  gyro_bias_x_, gyro_bias_y_, gyro_bias_z_);
    if (ax == 0 && ay == 0 && az == 0) {
        Serial.println(F("⚠ 三个加速度轴原始值全为 0：优先看 PWR_MGMT_2 / 芯片型号 / 模块焊接"));
    }
}

void ImuDriver::dumpRegs() {
    if (type_ == IMU_MPU6500) {
        mpu6500_.dumpRegs();
    } else if (type_ == IMU_MPU6050) {
        Serial.println(F("当前 IMU 走 I2C（MPU6050 系），本命令只对 SPI 的 6500/9250 做了寄存器转储"));
    } else {
        Serial.println(F("IMU 未初始化（type=NONE）：先看开机日志里的 IMU init FAILED 原因"));
    }
}

// ImuDriver 类方法
bool ImuDriver::begin() {
    // 先确认 I2C 引脚可用：经典 ESP32 的 GPIO8/9 是 SPI Flash 数据脚，
    // 拿它们去 Wire.begin() 会直接让 CPU 取不到指令 → 看门狗复位。
    if (!pinExists(kI2cSda) || !pinExists(kI2cScl) ||
        pinIsSystemBus(kI2cSda) || pinIsSystemBus(kI2cScl)) {
        Serial.printf("[imu] 错误：I2C 引脚 SDA=%d SCL=%d 在当前芯片上不可用（不存在或为 Flash 脚），跳过 IMU\n",
                      (int)(kI2cSda), (int)(kI2cScl));
        type_ = IMU_NONE;
        return false;
    }
    Wire.begin(kI2cSda, kI2cScl);
    if (testMpu6050()) {
        type_ = IMU_MPU6050;
        imuApplyAxisMap(s_imu_who, false);
        if (!mpu6050_.begin()) return false;
        Serial.println("Detected MPU6050/MPU9250 (I2C)");
        return true;
    }
    Wire.end();
    delay(10);
#if kEnableSpiImuProbe
    if (Mpu6500::initSpiPins() && testMpu6500()) {
        type_ = IMU_MPU6500;
        imuApplyAxisMap(s_imu_who, true);
        if (!mpu6500_.begin()) return false;
        Serial.println("Detected MPU6500/MPU9250 (SPI, 火龙果 2.0 的 IMU 插座)");
        return true;
    }
#else
    // 新板 MPU9250 走 I2C：不碰 SPI，避免引脚未接/接错时卡在 SPI 事务上
    Serial.println("SPI IMU probe disabled (kEnableSpiImuProbe=0)");
#endif
    type_ = IMU_NONE;
    return false;
}

bool ImuDriver::read(ImuSample *out) {
    if (type_ == IMU_MPU6050) return mpu6050_.read(out);
    if (type_ == IMU_MPU6500) return mpu6500_.read(out);
    return false;
}

void ImuDriver::calibrateGyro(uint16_t samples, uint16_t delay_ms) {
    if (type_ == IMU_MPU6050) mpu6050_.calibrateGyro(samples, delay_ms);
    else if (type_ == IMU_MPU6500) mpu6500_.calibrateGyro(samples, delay_ms);
}

bool ImuDriver::testMpu6050() {
    Wire.beginTransmission(kMpuAddr);
    Wire.write(0x75);
    if (Wire.endTransmission(false) != 0) return false;
    Wire.requestFrom(kMpuAddr, 1);
    if (Wire.available()) {
        uint8_t whoami = Wire.read();
        s_imu_who = whoami;
        // 0x68/0x69 = 进口原厂；0x70/0x71/0x73 = 国产克隆片（抄的 6500 身份值，寄存器兼容）
        return (whoami == 0x68 || whoami == 0x69 || whoami == 0x70 ||
                whoami == 0x71 || whoami == 0x73);
    }
    return false;
}

bool ImuDriver::testMpu6500() {
    uint8_t whoami = 0;
    digitalWrite(kSpiCs, LOW);
    SPI.transfer(0x75 | 0x80);
    whoami = SPI.transfer(0x00);
    digitalWrite(kSpiCs, HIGH);
    s_imu_who = whoami;
    // MPU6500=0x70，MPU9250=0x71，MPU9255=0x73（国产克隆片常见，寄存器兼容）
    return (whoami == 0x70 || whoami == 0x71 || whoami == 0x73);
}
