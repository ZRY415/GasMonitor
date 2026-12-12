/**
 * @file main.cpp
 * @brief 气体安全监测与联动控制系统 - 主调度
 *        架构: 时间片轮询(millis()) + 三级运行模式
 *          MODE_INTERMITTENT : RTC 10s STOP休眠唤醒（低功耗间歇）
 *          MODE_CONST        : 常读常电模式（充电中/报警态，不休眠）
 *          MODE_PWR_OFF      : 软关机（长按3s/低电过放进入；按键或充电唤醒）
 *        唤醒流程: RTC闹钟→MCU唤醒→传感器上电→预热→采样→判定→显示→断电→再睡
 */
#include <Arduino.h>
#include "config.h"
#include "o2_sensor.h"
#include "co2_sensor.h"
#include "pressure_sensor.h"
#include "display.h"
#if defined(ARDUINO_ARCH_ESP32)
#include <Wire.h>
#endif
#include "alarm.h"
#include "relay.h"
#include "buzzer.h"
#include "power_monitor.h"
#include "debug_log.h"
#include "selftest.h"
#include "wifi_server.h"
#include <string.h>

/* --------------------------- 运行模式 --------------------------- */
enum RunMode { MODE_INTERMITTENT = 0, MODE_CONST, MODE_PWR_OFF };
/* ESP32-S3(T3-S3): 间歇模式低功耗=深睡, 唤醒=复位重启 —— 用 RTC 内存保留模式:
 * RTC_DATA_ATTR 在冷启动时清零(恰为 MODE_INTERMITTENT), 深睡/复位后保持。
 * STM32: STOP 下 SRAM 保持, 普通 static 即可。 */
#if defined(ARDUINO_ARCH_ESP32)
static RTC_DATA_ATTR RunMode s_mode;
#else
static RunMode  s_mode = MODE_INTERMITTENT;
#endif
static bool     s_alarm_state   = false;  /* 上一报警态(切换即时报告) */
static bool     s_display_on    = false;  /* OLED开关(短按切换) */
static uint32_t s_last_wake     = 0;      /* 当前采样窗起点 */
static uint32_t s_alarm_ended_at = 0;     /* 报警解除时刻(30s后回间歇) */
static uint32_t s_display_off_at = 0;     /* 手动点亮自动熄屏时刻 */
static uint32_t s_press_last     = 0;     /* 常读模式压力采样节拍 */
static bool     s_press_alarm_reported = false; /* 压力报警即时输出去重 */
static bool     s_reserved_lp   = false;  /* 预留低功耗接口标志(默认不启用) */
static uint8_t  s_reserved_cnt  = 0;      /* 预留模式采样节拍计数 */
static bool     s_btn_was_down  = false;  /* 按键状态 */
static uint32_t s_btn_press_at  = 0;

/* 按键/充电 中断标志（由ISR置位，供休眠唤醒与软关机退出判定） */
static volatile bool s_btn_event = false;
static volatile bool s_chg_event = false;

/* ------------------------------------------------------------------ */
/* 中断服务                                                          */
/* ------------------------------------------------------------------ */
void btnISR() { s_btn_event = true; g_wake_int = true; }
void chgISR() { s_chg_event = true; g_wake_int = true; }

/* ------------------------------------------------------------------ */
/* 预留低功耗接口（需求5.5）：调用后关传感器电源、停用USB输出，        */
/* 任意报警阈值唤醒自动恢复。默认不启用，README说明用法。              */
/* ------------------------------------------------------------------ */
void enterReservedLowPower() {
    s_reserved_lp = true;
    g_power.sensorPowerOff();
    DBG_SERIAL.end();         /* 停用调试输出(省电) */
}

/* ------------------------------------------------------------------ */
/* 按键状态机（短按=点亮/翻页，长按3s=软关机）                        */
/* ------------------------------------------------------------------ */
static void buttonScan(uint32_t now) {
    bool down = (digitalRead(PIN_BTN) == LOW);      /* KEY接地按下 */
    if (down && !s_btn_was_down) {
        s_btn_press_at = now;
        s_btn_was_down = true;
    } else if (down && s_btn_was_down) {
        if ((int32_t)(now - s_btn_press_at) >= 3000u) {   /* 长按3s */
            s_btn_was_down = false;
            s_mode = MODE_PWR_OFF;
            g_dbg.print("[STATE] 长按3s→软关机\r\n");
        }
    } else if (!down && s_btn_was_down) {
        uint32_t hold = now - s_btn_press_at;
        s_btn_was_down = false;
        if (hold < 3000u) {                          /* 短按: 点亮/翻页 */
            if (!s_display_on) {
                s_display_on = true;
                g_disp.on(true);
                s_display_off_at = now + DISPLAY_AUTO_OFF_MS;
            } else {
                g_disp.setPage(g_disp.page() == DISP_PAGE_MAIN
                                   ? DISP_PAGE_PRESSURE : DISP_PAGE_MAIN);
                s_display_off_at = now + DISPLAY_AUTO_OFF_MS;
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* 显示与输出                                                      */
/* ------------------------------------------------------------------ */
static void applyDisplayData(uint32_t now) {
    g_disp.setO2(g_o2.value(), g_o2.isOnline());
    g_disp.setCO2(g_co2.value(), g_co2.isOnline());
    if (s_display_on) {
        g_disp.setStatus(g_alarm.activeConfirmed());
        g_disp.setBattery(g_power.batteryPercent(), g_power.isCharging(),
                          g_power.battLow(), g_power.battCritical());
        g_disp.setPressure(g_press.pressure());
        g_disp.update(now);                  /* 数据更新→刷屏≤100ms */
    }
}

/**
 * @brief 执行一次完整采样周期（间歇模式唤醒后）
 * @remark 预热等待用多个≤10ms delay 拼接，满足"阻塞delay每次≤10ms"约束 */
static void sampleCycle() {
    g_power.sensorPowerOn();                 /* PA1 门控上电 */
    uint32_t t = millis();
    while ((int32_t)(millis() - t) < (int32_t)O2_STABILIZE_MS)  delay(10);
    while ((int32_t)(millis() - t) < (int32_t)CO2_STABILIZE_MS) delay(10);

    g_o2.forceQuery();
    /* CO2 三合一模组为被动推帧（~1s/帧），无需查询，只排空接收 */

    /* 查询超时窗口内轮询接收（非阻塞） */
    uint32_t w = millis();
    while ((int32_t)(millis() - w) < (int32_t)QUERY_TIMEOUT_MS) {
        uint32_t nw = millis();
        g_o2.update(nw);
        g_co2.update(nw);
        delay(1);
    }
    g_o2.update(millis());
    g_co2.update(millis());

    /* 压力（与传感器同门控，唤醒量一次） */
    g_press.readOnce((float)g_power.vddMv());

    /* 报警判定（离线传-1, 不参与判定） */
    g_alarm.evaluate(g_o2.isOnline() ? g_o2.value() : -1.0f,
                     g_co2.isOnline() ? g_co2.value() : -1.0f,
                     g_press.valid() ? g_press.pressure() : -1.0f);

    /* 压力报警即时USB输出 */
    uint8_t rs = g_alarm.reasonMask();
    if ((rs & (RS_P_LOW | RS_P_HIGH)) && !s_press_alarm_reported) {
        g_dbg.pressAlarm(g_press.pressure(), g_cfg.press_low, g_cfg.press_high,
                         (rs & RS_P_LOW) != 0);
        s_press_alarm_reported = true;
    }
    if (!(rs & (RS_P_LOW | RS_P_HIGH))) s_press_alarm_reported = false;
}

/**
 * @brief 常读模式：O2 500ms / CO2 1000ms 各自周期，压力1s一次
 * @param now 当前毫秒 */
static void constSample(uint32_t now) {
    g_o2.update(now);
    g_co2.update(now);
    if ((int32_t)(now - s_press_last) >= (int32_t)ALARM_READ_PERIOD_MS) {
        s_press_last = now;
        g_press.readOnce((float)g_power.vddMv());
        g_alarm.evaluate(g_o2.isOnline() ? g_o2.value() : -1.0f,
                         g_co2.isOnline() ? g_co2.value() : -1.0f,
                         g_press.valid() ? g_press.pressure() : -1.0f);
    }
}

/**
 * @brief 报警输出：状态切换报告 + 蜂鸣器 + 继电器 + LED + 显示反白
 * @param now 当前毫秒 */
static void alarmOutputs(uint32_t now) {
    bool prep    = g_alarm.preAlert();         /* 一级: 蜂鸣器立即响(≤200ms) */
    bool confirm = g_alarm.activeConfirmed();  /* 二级: 联动/反白/闪烁 */

    /* 状态切换即时输出 */
    bool newAl = g_alarm.any();
    if (newAl != s_alarm_state) {
        if (newAl) {
            g_dbg.state("正常", "报警!");
            float v, th;
            const char *rs = g_alarm.lastReasonText(v, th);
            g_dbg.print("[ALARM] ");
            g_dbg.print(rs);
            g_dbg.print("\r\n");
        } else {
            g_dbg.state("报警!", "正常");
        }
        s_alarm_state = newAl;
    }

    /* 蜂鸣器: 一级即响；低电提示被报警覆盖 */
    g_buzzer.update(prep, g_power.battLow() && !prep, now);

    /* 继电器: 四路各自按原因位独立联动(仅确认报警)，解除后保持≥5s */
    g_relay.update(confirm ? g_alarm.reasonMask() : (uint8_t)RS_NONE, now);

    /* LED: 报警2Hz闪烁 / 正常常亮（极性见 config.h LED_ACTIVE_LOW） */
    digitalWrite(PIN_LED, confirm ? (((now / 250) % 2 == 0) ? LED_ON_LEVEL
                                                            : LED_OFF_LEVEL)
                                  : LED_OFF_LEVEL);
}

/**
 * @brief 显示自动熄屏管理（省电；充电/报警期间续延） */
static void displayAutoOff(uint32_t now) {
    if (!s_display_on) return;
    if ((int32_t)(now - s_display_off_at) < 0) return;
    if (g_power.isCharging() || g_alarm.any()) {
        s_display_off_at = now + 60000u;             /* 续延 */
    } else {
        s_display_on = false;
        g_disp.on(false);
        g_dbg.print("[DISP] 自动熄屏(非充电/无报警)\r\n");
    }
}

/**
 * @brief 软关机：短暂显示"再见"后进入 1s STOP 轮询，
 *        按键/充电/报警任一唤醒即重新开机 */
static void powerOffLoop() {
    g_power.sensorPowerOff();
    g_buzzer.off();
    if (s_display_on) {
        g_disp.clearAll();
        g_disp.drawCJKString((uint8_t)40, (uint8_t)26, "再见", true);
        g_disp.flush();
        delay(400);                                  /* 仅关机动效(诊断例外) */
    }
    g_disp.on(false);                                /* 熄屏省电 */

    while (s_mode == MODE_PWR_OFF) {
        g_power.iwdgFeed();                          /* 软关机期间也喂狗 */
        g_power.sampleNow();                         /* 检测充电接入 */
        bool wake = s_btn_event || s_chg_event ||
                    g_power.isCharging() || g_alarm.any();
        if (!wake) {
            g_power.sensorPowerOff();
            g_power.sleepFor(1000u);                 /* 1s STOP 轮询 */
            continue;
        }
        /* 退出软关机：先按常电处理(可能充电中) */
        s_mode = MODE_CONST;
        s_btn_event = false;
        s_chg_event = false;
        g_dbg.state("关机", "重启");
        return;
    }
}

/* ------------------------------------------------------------------ */
/* Arduino 入口                                                      */
/* ------------------------------------------------------------------ */
void setup() {

    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LED_OFF_LEVEL);            /* 上电LED灭 */
    pinMode(PIN_BTN, INPUT_PULLUP);                  /* ESP32:IO0(Boot键) / STM32:PA8 */

    /* 各模块初始化（容错，失败不阻塞） */
    g_power.begin();        /* 门控/ADC/I2C+IP5306/RTC/配置加载 */
    g_dbg.begin();
#if defined(ARDUINO_ARCH_ESP32)
    g_wifi.begin();         /* WiFi AP(网页仪表盘); 深睡唤醒不重开保活窗口 */
#endif
    g_o2.begin();
    g_co2.begin();
    g_press.begin();

    bool i2cOk = g_disp.begin();
#if defined(ARDUINO_ARCH_ESP32)
    /* FPC接触不良总线时好时坏: 启动阶段探测失败则重试几次 */
    for (uint8_t r = 0; !i2cOk && r < 5u; r++) {
        delay(300);
        i2cOk = g_disp.begin();
    }
    if (!i2cOk) g_dbg.print("[DISP] OLED启动阶段无应答(运行中将自动重试)\r\n");
#endif
    g_alarm.begin();
    g_relay.begin();
    g_buzzer.begin();
    g_power.iwdgInit();                              /* 独立看门狗 */

    /* 上电横幅+自检表 */
    g_dbg.banner(true, true, i2cOk, true, true,
#if defined(ARDUINO_ARCH_ESP32)
                 true,        /* ESP32无RTC外设概念, 恒true */
#else
                 (RCC->BDCR & RCC_BDCR_RTCEN) != 0u,
#endif
                 true);
#if PWR_5V_MONITOR_EN == 0
    g_dbg.print("[PWR] 5V轨监测未接线(PA0被电池占用)；如需监测改接PA0分压并配置宏\r\n");
#endif
#if defined(ARDUINO_ARCH_ESP32)
    /* 屏幕诊断: 官方引脚与交换序各扫一遍, 定位总线死因 (OLED=0x3C, 电源芯片=0x75) */
    const uint8_t i2cPairs[][2] = {{PIN_OLED_SDA, PIN_OLED_SCL}, {PIN_OLED_SCL, PIN_OLED_SDA}};
    for (const auto &pr : i2cPairs) {
        Wire.end();
        Wire.begin(pr[0], pr[1]);
        g_dbg.printf("[I2C] SDA=%u SCL=%u 扫描: ", pr[0], pr[1]);
        for (uint8_t a = 1; a < 0x78; a++) {
            Wire.beginTransmission(a);
            if (Wire.endTransmission() == 0u) { g_dbg.printf("0x%02X ", a); }
        }
        g_dbg.print("\r\n");
    }
    Wire.end();
    Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);       /* 恢复官方接线序 */
#endif

    /* 按键中断（深睡/STOP唤醒源）; 充电检测: STM32=CHRG脚中断, ESP32=IP5306 I2C轮询 */
    attachInterrupt(PIN_BTN, btnISR, CHANGE);
#if !defined(ARDUINO_ARCH_ESP32)
    attachInterrupt(PIN_CHRG, chgISR, CHANGE);
#endif

    /* 显示策略 */
    s_display_on = (DISPLAY_DEFAULT_ON != 0);
    if (s_display_on) g_disp.on(true);
    /* 默认常亮：到期时刻取一个"远未来"值。
     * 注意不能写 0xFFFFFFFF-60000，那样 (int32_t)(now - off_at) 会回绕成正数，
     * 上电第一轮就被判为已到期而立刻熄屏（表现为第二次上电黑屏）。 */
    s_display_off_at = millis() + 0x40000000u;       /* 约12天后才可能到期 */

#if defined(ARDUINO_ARCH_ESP32)
    /* 深睡唤醒=复位重启: 睡眠已在 sleepFor() 里完成 → 唤醒后立即采样 */
    s_last_wake = 0;
#else
    s_last_wake = millis() + WAKE_PERIOD_MS;   /* STOP唤醒: 先等满一个周期再采样 */
#endif
}

void loop() {
    uint32_t now = millis();
    g_power.iwdgFeed();                              /* 喂狗(唤醒后立即喂) */

    buttonScan(now);

    { /* 屏幕总线看门狗: FPC接触不良导致掉线后自动重连(begin内含0x3C探测) */
        static uint32_t s_disp_wd = 0;
        static bool s_disp_lost = false;
        if ((int32_t)(now - s_disp_wd) >= 2000) {
            s_disp_wd = now;
            bool alive = g_disp.probeI2C();
            if (alive && s_disp_lost) {
                if (g_disp.begin()) {
                    s_disp_lost = false;
                    if (s_display_on) g_disp.on(true);
                    g_dbg.print("[DISP] OLED重新上线\r\n");
                }
            } else if (!alive && !s_disp_lost) {
                s_disp_lost = true;
                g_dbg.print("[DISP] OLED失联(每5s重试)\r\n");
            } else if (!alive) {
                g_disp.begin();                        /* 掉线期间静默重试 */
            }
        }
    }

    /* 自检命令检测（上电5s内 TEST / -D TEST_MODE） */
    g_selftest.poll(now);

    /* 电源周期采样(1s) */
    g_power.update(now);

    /* WiFi直连服务: 处理HTTP请求; 充电/报警时保活 */
    g_run_mode = (uint8_t)s_mode;
    g_wifi.update(now, g_power.isCharging() || g_alarm.any());

    /* 电池过放 → 强制软关机 */
    if (g_power.battShutdown() && s_mode != MODE_PWR_OFF) {
        g_dbg.pwr("电池过放", g_power.batteryVolts());
        s_mode = MODE_PWR_OFF;
    }

    /* ---- 模式调度 ---- */
    switch (s_mode) {
    case MODE_PWR_OFF:
        powerOffLoop();
        return;                                      /* 函数内含STOP轮询 */

    case MODE_INTERMITTENT: {
        /* 1) 采样窗口到点：完整采样→判定→输出
         *    预留低功耗模式(enterReservedLowPower)下仅每4窗采样一次 */
        if ((int32_t)(now - s_last_wake) >= (int32_t)WAKE_PERIOD_MS) {
            s_last_wake = now;
            if (s_reserved_lp) {
                if (++s_reserved_cnt % 4u == 0u) sampleCycle();
            } else {
                sampleCycle();
            }
            alarmOutputs(now);
            applyDisplayData(now);
            if (g_alarm.any() || g_power.isCharging()) {
                s_mode = MODE_CONST;                 /* 报警/充电 → 常电 */
                break;
            }
        }
        /* 2) 空窗轻任务 */
        g_o2.update(now);                            /* 放空串口缓冲 */
        g_co2.update(now);
        applyDisplayData(now);
        g_dbg.update(now);
        displayAutoOff(now);

        /* WiFi 有人访问 → 切常读模式(不休眠, 保持无线电) */
        if (g_wifi.requestActive()) {
            s_mode = MODE_CONST;
            break;
        }
        { /* 每秒推送 JSON 遥测（Web Serial 上位机用） */
            static uint32_t s_last_tel = 0;
            if ((int32_t)(now - s_last_tel) >= 1000) {
                s_last_tel = now;
                g_dbg.telemetry(now, g_o2.isOnline(), g_co2.isOnline(),
                                g_press.valid(), g_relay.isOn(2), (uint8_t)s_mode);
            }
        }

        /* 3) 睡眠到下一个采样窗口（remain 以有符号差计算防下溢） */
        if (!g_alarm.any() && !g_power.isCharging()) {
#if DEMO_NO_SLEEP && defined(ARDUINO_ARCH_ESP32)
            /* 演示模式: 禁止深睡, 屏幕常亮, 空转等下个采样窗 */
            delay(10);
#else
            int32_t  el = (int32_t)(now - s_last_wake);
            uint32_t remain = (el >= (int32_t)WAKE_PERIOD_MS)
                                  ? 1000u
                                  : (uint32_t)((int32_t)WAKE_PERIOD_MS - el);
            g_power.sensorPowerOff();
            g_power.sleepFor(remain);
            g_power.sensorPowerOn();                 /* 预上电，回窗前预热 */
#endif
        }
        break;
    }

    case MODE_CONST: {
        g_wifi.ensureOn();                           /* 常读模式确保无线电在线 */
        constSample(now);
        alarmOutputs(now);
        applyDisplayData(now);
        g_dbg.update(now);
        displayAutoOff(now);
        { /* 每秒推送 JSON 遥测（Web Serial 上位机用） */
            static uint32_t s_last_tel = 0;
            if ((int32_t)(now - s_last_tel) >= 1000) {
                s_last_tel = now;
                g_dbg.telemetry(now, g_o2.isOnline(), g_co2.isOnline(),
                                g_press.valid(), g_relay.isOn(2), (uint8_t)s_mode);
            }
        }

        /* 退出条件：无报警且无充电，且WiFi无访问 */
        if (!g_alarm.any() && !g_power.isCharging() && !g_wifi.requestActive()) {
            if (s_alarm_ended_at == 0u) s_alarm_ended_at = now;  /* 开始计时 */
            if ((int32_t)(now - s_alarm_ended_at) >= (int32_t)ALARM_RETURN_DELAY_MS) {
                s_mode = MODE_INTERMITTENT;          /* 报警解除30s后回间歇 */
                s_last_wake = now + WAKE_PERIOD_MS;
                s_alarm_ended_at = 0;
            }
        } else {
            s_alarm_ended_at = 0;                     /* 仍在报警/充电: 重置计时 */
        }
        delay(10);
        break;
    }
    default:
        s_mode = MODE_INTERMITTENT;
        break;
    }
}