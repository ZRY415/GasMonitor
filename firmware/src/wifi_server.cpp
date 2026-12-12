/**
 * @file wifi_server.cpp
 * @brief WiFi 直连服务实现（AP + 网页仪表盘 + 遥测JSON接口）。
 *
 * 设计要点:
 *  - 不依赖路由器: 设备自身开热点, 手机/电脑直连后访问 http://192.168.4.1
 *  - 网页本体(32KB)烧在固件里(PROGMEM), 浏览器打开即得, 无需文件系统
 *  - /api/data 的JSON字段与 USB CDC 串口遥测(debug_log.telemetry)完全一致,
 *    dashboard.html 无需改数据结构, 双通道(WiFi/串口)自动二选一
 *  - 电源策略见 wifi_server.h 文件头
 */
#include "wifi_server.h"
#include "debug_log.h"

/* 当前运行模式(定义在 main.cpp... 实际定义在此, 遥测JSON透传给网页) */
volatile uint8_t g_run_mode = 0u;

#if defined(ARDUINO_ARCH_ESP32)
#include <Arduino.h>
#include "config.h"
#include <WiFi.h>
#include <WebServer.h>
#include <esp_sleep.h>
#include "wifi_dashboard.h"
#include "o2_sensor.h"
#include "co2_sensor.h"
#include "pressure_sensor.h"
#include "power_monitor.h"
#include "alarm.h"
#include "relay.h"

WifiServer g_wifi;

static WebServer s_server(WIFI_PORT);

/* ---------- HTTP 处理 ---------- */
static void handleRoot() {
    s_server.send_P(200, "text/html", DASHBOARD_HTML);
}

static void handleData() {
    char buf[320];
    float o2v  = g_o2.isOnline()    ? g_o2.value()   : -1.0f;
    float co2v = g_co2.isOnline()   ? g_co2.value()  : -1.0f;
    float pv   = g_press.valid()    ? g_press.pressure() : -1.0f;
    int n = snprintf(buf, sizeof(buf),
        "{\"t\":%lu,\"o2\":%.1f,\"co2\":%.0f,\"p\":%.3f,"
        "\"batt\":%d,\"battv\":%.2f,\"chg\":%d,"
        "\"alm\":%u,\"fan\":%d,"
        "\"o2ok\":%d,\"co2ok\":%d,\"pok\":%d,\"mode\":%u}",
        (unsigned long)millis(), o2v, co2v, pv,
        g_power.batteryPercent(), g_power.batteryVolts(),
        g_power.isCharging() ? 1 : 0,
        (unsigned)g_alarm.level(),
        g_relay.isOn() ? 1 : 0,
        g_o2.isOnline() ? 1 : 0, g_co2.isOnline() ? 1 : 0,
        g_press.valid() ? 1 : 0,
        (unsigned)g_run_mode);
    if (n <= 0) { s_server.send(500, "text/plain", "err"); return; }
    s_server.send(200, "application/json", buf);
}

/* 未知路径一律回主页(方便手机输入纯IP访问) */
static void handleNotFound() {
    s_server.sendHeader("Location", "/", true);
    s_server.send(302, "text/plain", "");
}

/* ---------- AP 启停 ---------- */
void WifiServer::startAp() {
    char ssid[32];
    /* SSID = 前缀 + 芯片efuse MAC后4位hex, 多台设备不撞名 */
    uint64_t mac = ESP.getEfuseMac();
    snprintf(ssid, sizeof(ssid), "%s%04X", WIFI_AP_SSID_PREFIX,
             (unsigned)((mac >> 16) & 0xFFFFu));

    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, WIFI_AP_PASS, WIFI_AP_CHAN);
    _on       = true;
    _last_req = millis();

    s_server.on("/",         HTTP_GET, handleRoot);
    s_server.on("/api/data", HTTP_GET, handleData);
    s_server.onNotFound(handleNotFound);
    s_server.begin();

    g_dbg.print("[WIFI] AP up: ");
    g_dbg.print(ssid);
    g_dbg.print("  pass=");
    g_dbg.print(WIFI_AP_PASS);
    g_dbg.print("  http://");
    g_dbg.print(WiFi.softAPIP().toString().c_str());
    g_dbg.print("/\r\n");
}

void WifiServer::begin() {
    /* 只有冷启动(上电/复位键)才开保活窗口; 深睡定时器/按键唤醒不开,
     * 否则间歇模式每10s重启都会重开窗口 → 永远睡不着 */
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    if (cause == ESP_SLEEP_WAKEUP_UNDEFINED) {
        _boot_deadline = millis() + WIFI_BOOT_WINDOW_MS;
        startAp();
    }
}

void WifiServer::ensureOn() {
    if (!_on) startAp();
}

bool WifiServer::requestActive() const {
    if (!_on) return false;
    uint32_t now = millis();
    if (now < _boot_deadline) return true;                             /* 冷启动窗口 */
    return (now - _last_req) < WIFI_IDLE_TIMEOUT_MS;                   /* 最近有访问 */
}

void WifiServer::update(uint32_t now, bool keepAlive) {
    if (!_on) return;
    s_server.handleClient();

    bool active = (now < _boot_deadline) ||
                  ((now - _last_req) < WIFI_IDLE_TIMEOUT_MS);
    if (!active && !keepAlive) {
        /* 无人使用且不在充电/报警: 关无线电省电(深睡后重新评估) */
        s_server.stop();
        WiFi.mode(WIFI_OFF);
        _on = false;
        g_dbg.print("[WIFI] idle timeout, radio off\r\n");
    }
}

#else /* ================= STM32: 仅定义空壳实例 ================= */

WifiServer g_wifi;

#endif /* ARDUINO_ARCH_ESP32 */
