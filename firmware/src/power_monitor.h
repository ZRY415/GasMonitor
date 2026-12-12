/**
 * @file power_monitor.h
 * @brief 电源监测 + 低功耗管理 + Flash掉电存储（模拟EEPROM）。
 *   - 内部 VREFINT(ADC通道17) 反算 VDD(3.3V±5% 判定)
 *   - PA0 电池分压 → 电量%（电压-电量查表）
 *   - TP4056 CHRG(PB11) 充电检测
 *   - RTC 闹钟 + STOP 模式间歇休眠（HAL PWR/RTC/EXTI 直接操作）
 *   - 配置结构体 g_cfg 的加载/保存（Flash 最后一页）
 */
#ifndef __POWER_MONITOR_H__
#define __POWER_MONITOR_H__

#include <Arduino.h>
#include "config.h"

/* 电池电压→电量查表（2串锂电，4.2x2=8.4V=100%, 3.0x2=6.0V=0%，非线性间插） */
typedef struct { float v; int pct; } BattTblEntry;

class PowerMonitor {
public:
    /** @brief 初始化：GPIO、ADC基准、RTC备份域、加载Flash配置 */
    void begin();
    /** @brief 初始化IWDG（主循环喂狗；唤醒ISR与主循环共同喂） */
    void iwdgInit();
    /** @brief 主循环喂狗 */
    void iwdgFeed();

    /**
     * @brief 周期更新电源状态（内部1s采样节拍）
     * @param now 当前毫秒
     * @return 无 */
    void update(uint32_t now);

    /** @brief 实测VDD(mV)，基于VREFINT */
    uint16_t vddMv() const { return _vdd_mv; }
    /** @brief 电池电压(V) */
    float batteryVolts() const { return _batt_v; }
    /** @brief 电量百分比(0~100) */
    int   batteryPercent() const { return _batt_pct; }
    /** @brief 是否充电中（PB11低电平） */
    bool  isCharging() const { return _charging; }
    /** @brief 3.3V是否偏离±5% */
    bool  vddAbnormal() const { return _vdd_mv < VDD_OK_MIN_MV || _vdd_mv > VDD_OK_MAX_MV; }
    /** @brief 低电量(<20%) */
    bool  battLow() const { return _batt_pct < BATT_LOW_PERCENT; }
    /** @brief 临界过放(<10%) */
    bool  battCritical() const { return _batt_pct < 10; }
    /** @brief 过放强制休眠(<6.0V) */
    bool  battShutdown() const { return _batt_v < BATT_SHUTDOWN_V; }

    /** @brief 传感器电源门控开启（PA1输出按 SENSOR_PWR_ACTIVE_HIGH 语法上电） */
    void sensorPowerOn();
    /** @brief 传感器电源门控关闭 */
    void sensorPowerOff();

    /**
     * @brief 进入STOP模式休眠指定时长（RTC闹钟唤醒；<1s按1s）
     * @param ms 睡眠毫秒
     * @return 无
     * @remark 唤醒后自动恢复72MHz时钟并喂看门狗 */
    void sleepFor(uint32_t ms);

    /** @brief 自检/调试注入电池电压（替代真实采样） */
    void setSimBatteryV(float v) { _sim_batt_v = v; }
    /** @brief 自检用：立即同步采样一次 */
    void sampleNow();

    /** @brief Flash 配置加载/保存 */
    void loadConfig();
    void saveConfig();

private:
    /* 状态 */
    uint16_t _vdd_mv;
    float    _batt_v;
    int      _batt_pct;
    bool     _charging;
    float    _sim_batt_v;      /*!< -1=真实采样 */
    uint32_t _next_sample_at;

    /* 内部方法 */
    uint16_t readVrefInt();          /*!< 读VREFINT原始值 */
    void     sample();               /*!< 采样VDD/电池/充电脚 */
    int      voltsToPercent(float v);/*!< 查表插值 */
    bool     flashErasePage(uint32_t addr);
    bool     flashWriteHalf(uint32_t addr, uint16_t data);
    uint32_t crc32(const uint8_t *buf, uint32_t len);
};

extern PowerMonitor g_power;   /*!< 全局单例 */

/* ---- 低功耗：RTC/EXTI 相关（供 main 与 ISR 共用） ---- */
/** @brief RTC唤醒源初始化（EXTI17 + RTC闹钟 + LSE/LSI时钟） */
void lowPowerRtcInit();
/** @brief 将RTC闹钟设定为 当前+sec 秒后 */
void lowPowerSetAlarm(uint32_t sec);
/** @brief 恢复系统72MHz时钟（STOP退出后调用） */
void lowPowerRestoreClock();
/** @brief 是否由RTC闹钟唤醒 */
bool lowPwrWakenByRtc();
/** @brief RTC当前秒计数（调试） */
uint32_t powerNowSeconds();
/** @brief 按键/充电检测脚的中断标志（软关机唤醒用） */
extern volatile bool g_wake_int;

#endif /* __POWER_MONITOR_H__ */