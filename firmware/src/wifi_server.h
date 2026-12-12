/**
 * @file wifi_server.h
 * @brief WiFi 直连服务（ESP32-S3/T3-S3 专属；STM32 无线电硬件, 提供空壳保持调用点不变）。
 *
 * 功能:
 *  - AP 模式热点: SSID=GasMonitor-xxxx(芯片ID后4位), 密码12345678, IP 192.168.4.1
 *  - HTTP 服务: GET /        → 内嵌网页仪表盘(wifi_dashboard.h, PROGMEM)
 *               GET /api/data → 1Hz 遥测JSON(字段与USB串口遥测完全一致)
 *  - 电源管理: 冷启动后保持 WIFI_BOOT_WINDOW_MS; 之后若有访问则续命
 *             WIFI_IDLE_TIMEOUT_MS; 窗口过期且不在充电/报警 → 自动关WiFi省电
 *  - 深睡唤醒(定时器/按键)重启不会重开冷启动窗口, 只有断电重开/复位才重开
 */
#pragma once

#include <stdint.h>   /* uint32_t/uint8_t —— 本头文件先于Arduino.h被包含 */

#if defined(ARDUINO_ARCH_ESP32)

class WifiServer {
public:
    void begin();                                  /*!< 上电初始化(自动判断冷启动/深睡唤醒) */
    void update(uint32_t now, bool keepAlive);     /*!< 主循环驱动; keepAlive=充电或报警中 */
    void ensureOn();                               /*!< 需要时拉起AP(进入常显模式时调用) */
    bool requestActive() const;                    /*!< WiFi访问窗口是否有效(设备应保持常显) */
    bool on() const { return _on; }
private:
    void startAp();
    bool     _on            = false;
    uint32_t _boot_deadline = 0;   /*!< 冷启动保活窗口截止时间 */
    uint32_t _last_req      = 0;   /*!< 最近一次HTTP请求时刻 */
};

#else /* STM32: 空壳, 调用点无需条件编译 */

class WifiServer {
public:
    void begin() {}
    void update(uint32_t, bool) {}
    void ensureOn() {}
    bool requestActive() const { return false; }
    bool on() const { return false; }
};

#endif /* ARDUINO_ARCH_ESP32 */

extern WifiServer g_wifi;
extern volatile uint8_t g_run_mode;   /*!< 当前运行模式(遥测JSON用, main.cpp维护) */
