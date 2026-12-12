/**
 * @file debug_log.h
 * @brief 调试信息输出模块（DBG_SERIAL 115200 8N1；NUCLEO 上为板载 ST-Link 虚拟串口）。
 *        输出策略:
 *         - 传感器原始帧(十六进制): 每200ms输出最近收到的原始帧
 *         - 解析后浓度: 每500ms一次 [DATA] O2=..%VOL CO2=..mg/m³
 *         - 系统状态: 状态切换即时 [STATE] 正常→报警
 *         - 报警原因: 触发时即时 [ALARM] 具体参数及数值
 */
#ifndef __DEBUG_LOG_H__
#define __DEBUG_LOG_H__

#include <Arduino.h>
#include "config.h"

class DebugLog {
public:
    /** @brief 初始化：打开 DBG_SERIAL（NUCLEO 上为板载 ST-Link 虚拟串口） */
    void begin();
    /**
     * @brief 周期驱动（时间片调度：200ms原始帧 / 500ms解析值，非阻塞）
     * @param now 当前毫秒
     * @return 无 */
    void update(uint32_t now);

    /* ---- 供其它模块调用的输出接口（全部走 DBG_SERIAL） ---- */
    /** @brief 输出一行原始文本 */
    void print(const char *s);
    /** @brief 简易格式化输出（仅支持整数/%s，浮点请用fmt_float） */
    void printf(const char *fmt, ...);
    /** @brief 浓度数据行 */
    void data(float o2, float co2, float p);
    /** @brief 状态切换行 */
    void state(const char *from, const char *to);
    /** @brief 报警行 */
    void alarm(const char *reason, float val, float th);
    /** @brief 电源告警行 */
    void pwr(const char *msg, float v);
    /** @brief 压力异常行 */
    void pressAlarm(float p, float lo, float hi, bool low);
    /** @brief 系统启动横幅+自检表 */
    void banner(bool u1, bool u2, bool i2c, bool adc, bool iwdg, bool rtc, bool usb);
    /** @brief 普通错误行 */
    void error(const char *s);
    /**
     * @brief 输出 JSON 遥测帧（供上位机/Web Serial 解析）
     *        格式: {"t":ms,"o2":%,"co2":mgm3,"p":MPa,"batt":%,"chg":0/1,
     *               "alm":level,"fan":0/1,"o2ok":0/1,"co2ok":0/1,"pok":0/1,"mode":0-2}
     */
    void telemetry(uint32_t now, bool o2_online, bool co2_online,
                   bool press_valid, bool relay_on, uint8_t mode);

    /** @brief 串口命令是否可用（自检输入检测） */
    bool avail() { return DBG_SERIAL.available() > 0; }
    /** @brief 读取一个命令字节（自检输入） */
    int  read()  { return DBG_SERIAL.read(); }

private:
    uint32_t _next_raw_at;
    uint32_t _next_data_at;
    char     _buf[200];
};

extern DebugLog g_dbg;   /*!< 全局单例 */

#endif /* __DEBUG_LOG_H__ */