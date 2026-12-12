/**
 * @file debug_log.cpp
 * @brief 调试输出实现（DBG_SERIAL；不依赖动态内存）。
 */
#include "debug_log.h"
#include "o2_sensor.h"
#include "co2_sensor.h"
#include "pressure_sensor.h"
#include "alarm.h"
#include "power_monitor.h"
#include <stdarg.h>
#include <string.h>
#include <stdio.h>

#define RAW_PRINT_MS   200u
#define DATA_PRINT_MS  500u

DebugLog g_dbg;

/**
 * @brief RAW 行安全追加：snprintf 截断时返回"应写长度"，直接累加会使 n 超过
 *        _buf 容量，导致后续 sizeof(_buf)-n 下溢并越界写。本函数把 n 钳位在
 *        cap-2（预留行尾 \r\n），保证任意内容组合下不越界。
 * @param buf 目标缓冲   @param cap 缓冲总长   @param n 当前已用长度
 * @param fmt 格式串
 * @return 更新后的 n（永不小于传入值、永不越界） */
static int rawAppend(char *buf, size_t cap, int n, const char *fmt, ...) {
    if (n < 0 || n >= (int)(cap - 2)) return n;
    va_list ap;
    va_start(ap, fmt);
    int add = vsnprintf(buf + n, cap - (size_t)n, fmt, ap);
    va_end(ap);
    if (add < 0) return n;
    int total = n + add;
    return (total > (int)(cap - 2)) ? (int)(cap - 2) : total;
}

/**
 * @brief 初始化调试串口 DBG_SERIAL（BluePill 上为 USART2，外接 USB-TTL/CH340）
 */
void DebugLog::begin() {
#if defined(ARDUINO_ARCH_ESP32)
    /* ESP32(T3-S3): DBG_SERIAL = USB CDC(板载USB-C), 无需绑引脚 */
    DBG_SERIAL.begin(115200);
    delay(30);                    /* USB CDC 枚举小等待(诊断例外) */
#else
    /* BluePill 变体同样未定义 PIN_SERIAL2_TX/RX：Serial2(USART2) 的引脚
     * 默认 NC，必须显式绑定 PA2(TX)/PA3(RX)（接 CH340），否则 USART2
     * 虽使能但 PA2 悬空，串口输出全是乱码。须在 begin() 之前设置。 */
    DBG_SERIAL.setTx(PA2);
    DBG_SERIAL.setRx(PA3);
    DBG_SERIAL.begin(115200);      /* 硬件串口固定 115200-8N1，无需等待主机枚举 */
#endif
    _next_raw_at  = millis() + RAW_PRINT_MS;
    _next_data_at = millis() + DATA_PRINT_MS;
}

/**
 * @brief 驱动调试输出（时间片调度，非阻塞）
 * @param now 当前毫秒 */
void DebugLog::update(uint32_t now) {
    /* 1. 原始帧(16进制) 每200ms：取两传感器最近一帧 */
    if ((int32_t)(now - _next_raw_at) >= 0) {
        _next_raw_at = now + RAW_PRINT_MS;
        uint8_t l1 = 0, l2 = 0;
        const uint8_t *r1 = g_o2.lastRaw(l1);
        const uint8_t *r2 = g_co2.lastRaw(l2);
        int n = snprintf(_buf, sizeof(_buf), "[RAW] O2:");
        if (l1 == 0u) { n = rawAppend(_buf, sizeof(_buf), n, " --"); }
        for (uint8_t i = 0; i < l1; i++)
            n = rawAppend(_buf, sizeof(_buf), n, " %02X", r1[i]);
        {   /* O2 物理层诊断: 累计字节数 + 锁定波特率 + 自适应结果 + RX空闲电平 + 丢弃字节 */
            uint8_t nl = 0;
            const uint8_t *nz = g_o2.lastNoise(nl);
            n = rawAppend(_buf, sizeof(_buf), n, " rx=%lu err=%u b=%u%s L=%c",
                          (unsigned long)g_o2.rxBytes(), g_o2.errCount(),
                          (unsigned)g_o2.baud(), g_o2.probeOk() ? "P" : "-",
                          g_o2.lineIdleHigh() ? 'H' : 'L');
            if (g_o2.validCount() == 0u && nl > 0u) {
                n = rawAppend(_buf, sizeof(_buf), n, " n:");
                for (uint8_t i = 0; i < nl; i++)
                    n = rawAppend(_buf, sizeof(_buf), n, " %02X", nz[i]);
            }
            /* 有效帧解码: U=单位编码(4=%VOL) D=小数位编码(0/4/8/C) S=状态字(1=正常,0=预热,F=通信故障) T=气体类型(67=O2) */
            if (g_o2.validCount() > 0u) {
                n = rawAppend(_buf, sizeof(_buf), n, " U=%u D=%u S=%02X T=%u",
                              (unsigned)g_o2.unitCode(), (unsigned)g_o2.decDigits(),
                              (unsigned)g_o2.statusWord(), (unsigned)g_o2.gasType());
            }
        }
        n = rawAppend(_buf, sizeof(_buf), n, " | CO2:");
        if (l2 == 0u) { n = rawAppend(_buf, sizeof(_buf), n, " --"); }
        for (uint8_t i = 0; i < l2; i++)
            n = rawAppend(_buf, sizeof(_buf), n, " %02X", r2[i]);
        {   /* CO2 物理层诊断: 累计字节数 + 波特率 + RX空闲电平 + 协议 + 丢弃字节 */
            uint8_t nl2 = 0;
            const uint8_t *nz2 = g_co2.lastNoise(nl2);
            n = rawAppend(_buf, sizeof(_buf), n, " rx=%lu err=%u b=%lu L=%c p=%u",
                          (unsigned long)g_co2.rxBytes(), g_co2.errCount(),
                          (unsigned long)g_co2.baud(),
                          g_co2.lineIdleHigh() ? 'H' : 'L', (unsigned)g_co2.protocol());
            if (g_co2.validCount() == 0u && nl2 > 0u) {
                n = rawAppend(_buf, sizeof(_buf), n, " n:");
                for (uint8_t i = 0; i < nl2; i++)
                    n = rawAppend(_buf, sizeof(_buf), n, " %02X", nz2[i]);
            }
        }
        snprintf(_buf + n, sizeof(_buf) - n, "\r\n");   /* rawAppend 已预留 ≥2 字节 */
        print(_buf);
    }

    /* 2. 解析后浓度 每500ms */
    if ((int32_t)(now - _next_data_at) >= 0) {
        _next_data_at = now + DATA_PRINT_MS;
        data(g_o2.value(), g_co2.value(), g_press.pressure());
    }
}

/**
 * @brief 输出一行
 * @param s 文本 */
void DebugLog::print(const char *s) { DBG_SERIAL.print(s); }

/**
 * @brief 简易格式化（整型/%s，无%f；避免printf浮点运行时依赖）
 * @param fmt 格式串 */
void DebugLog::printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(_buf, sizeof(_buf), fmt, ap);
    va_end(ap);
    print(_buf);
}

/**
 * @brief 解析后浓度行
 * @param o2 O2 %VOL
 * @param co2 CO2 mg/m³
 * @param p 压力MPa */
void DebugLog::data(float o2, float co2, float p) {
    int n = snprintf(_buf, sizeof(_buf), "[DATA] O2=%.1f%%VOL CO2=%.0fmg/m3",
                     o2, co2);
    if (p >= 0.0f) n += snprintf(_buf + n, sizeof(_buf) - n, " P=%.3fMPa", p);
    snprintf(_buf + n, sizeof(_buf) - n, "\r\n");
    print(_buf);
}

/**
 * @brief 状态切换行（触发时即时输出）
 * @param from 原状态
 * @param to 新状态 */
void DebugLog::state(const char *from, const char *to) {
    snprintf(_buf, sizeof(_buf), "[STATE] %s→%s\r\n", from, to);
    print(_buf);
}

/**
 * @brief 报警原因行
 * @param reason 原因文本
 * @param val 超标值
 * @param th 阈值 */
void DebugLog::alarm(const char *reason, float val, float th) {
    char v1[16], v2[16];
    fmt_float(v1, val, 1);
    fmt_float(v2, th, 1);
    snprintf(_buf, sizeof(_buf), "[ALARM] %s: %s (阈%s)\r\n",
             reason, v1, v2);
    print(_buf);
}

/**
 * @brief 电源告警行
 * @param msg 描述
 * @param v 电压值 */
void DebugLog::pwr(const char *msg, float v) {
    char vv[16];
    fmt_float(vv, v, 2);
    snprintf(_buf, sizeof(_buf), "[PWR] %s: %sV\r\n", msg, vv);
    print(_buf);
}

/**
 * @brief 压力异常行
 * @param p 压力MPa
 * @param lo 低压阈值
 * @param hi 高压阈值
 * @param low true=低压 */
void DebugLog::pressAlarm(float p, float lo, float hi, bool low) {
    char pp[16];
    fmt_float(pp, p, 3);
    if (low) {
        snprintf(_buf, sizeof(_buf), "[ALARM] 压力异常: %s MPa (下限%.2f)\r\n", pp, lo);
    } else {
        snprintf(_buf, sizeof(_buf), "[ALARM] 压力异常: %s MPa (上限%.2f)\r\n", pp, hi);
    }
    print(_buf);
}

/**
 * @brief 系统启动横幅+自检表
 * @param u1 uart1状态  @param u2 uart2状态  @param i2c I2C状态
 * @param adc ADC状态   @param iwdg 看门狗  @param rtc RTC
 * @param usb USB状态 */
void DebugLog::banner(bool u1, bool u2, bool i2c, bool adc,
                      bool iwdg, bool rtc, bool usb) {
    print("\r\n==================================================\r\n");
    print("     气体安全监测与联动控制系统  GASMON v1.0\r\n");
    snprintf(_buf, sizeof(_buf), "     编译: %s %s\r\n", __DATE__, __TIME__);
    print(_buf);
    print("==================================================\r\n");
    snprintf(_buf, sizeof(_buf),
             " 外设自检: UART1[%s] UART2[%s] I2C[%s] ADC[%s]\r\n"
             "            IWDG[%s] RTC[%s] VCP[%s]\r\n",
             u1 ? "OK" : "FAIL", u2 ? "OK" : "FAIL", i2c ? "OK" : "FAIL",
             adc ? "OK" : "FAIL", iwdg ? "OK" : "FAIL",
             rtc ? "OK" : "FAIL", usb ? "OK" : "FAIL");
    print(_buf);
    print(" 唤醒周期: ");
    snprintf(_buf, sizeof(_buf), "%u ms\r\n", (unsigned)WAKE_PERIOD_MS);
    print(_buf);
    print("==================================================\r\n");
}

/**
 * @brief 错误行
 * @param s 描述 */
void DebugLog::error(const char *s) {
    snprintf(_buf, sizeof(_buf), "[ERR] %s\r\n", s);
    print(_buf);
}

/**
 * @brief JSON 遥测帧输出（供 Web Serial / 上位机解析）
 *        每秒一次，附在原有调试输出之后。
 */
void DebugLog::telemetry(uint32_t now, bool o2_online, bool co2_online,
                         bool press_valid, bool relay_on, uint8_t mode) {
    char ob[16], cb[16], pb[16], bb[16];
    fmt_float(ob, g_o2.value(), 1);
    fmt_float(cb, g_co2.value(), 0);
    fmt_float(pb, g_press.pressure(), 3);
    fmt_float(bb, g_power.batteryVolts(), 2);
    const char *o2s  = o2_online  ? ob : "-1";
    const char *co2s = co2_online ? cb : "-1";
    const char *ps   = press_valid ? pb : "-1";
    int n = snprintf(_buf, sizeof(_buf),
        "{\"t\":%lu,\"o2\":%s,\"co2\":%s,\"p\":%s,"
        "\"batt\":%d,\"battv\":%s,\"chg\":%d,"
        "\"alm\":%u,\"fan\":%d,"
        "\"o2ok\":%d,\"co2ok\":%d,\"pok\":%d,\"mode\":%u}\r\n",
        (unsigned long)now, o2s, co2s, ps,
        g_power.batteryPercent(), bb,
        g_power.isCharging() ? 1 : 0,
        (unsigned)g_alarm.level(),
        relay_on ? 1 : 0,
        o2_online ? 1 : 0, co2_online ? 1 : 0, press_valid ? 1 : 0,
        (unsigned)mode);
    (void)n;
    print(_buf);
}