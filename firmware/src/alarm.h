/**
 * @file alarm.h
 * @brief 报警判定模块：阈值+两级去抖（Level1单次超阈立即预警→蜂鸣器≤200ms；
 *        Level2连续3次确认→正式报警+联动）+ 报警原因管理 + 回差解除。
 */
#ifndef __ALARM_H__
#define __ALARM_H__

#include <Arduino.h>
#include "config.h"

/* 报警级别 */
enum AlarmLevel {
    ALM_NONE = 0,     /*!< 无报警 */
    ALM_PRE,          /*!< 一级预警：单次超阈，蜂鸣器立刻响（≤200ms延迟） */
    ALM_ACTIVE        /*!< 二级确认：连续超阈，继电器/反白/闪烁全开 */
};

/* 报警原因位（可多选） */
enum AlarmReason {
    RS_NONE     = 0u,
    RS_O2_LOW   = 1u << 0,   /*!< 氧气过低 <19.5% */
    RS_O2_HIGH  = 1u << 1,   /*!< 氧气过高 >23% */
    RS_CO2_HIGH = 1u << 2,   /*!< CO2超标 >1000mg/m³ */
    RS_P_LOW    = 1u << 3,   /*!< 压力过低 */
    RS_P_HIGH   = 1u << 4    /*!< 压力过高 */
};

class Alarm {
public:
    /** @brief 初始化：读取 g_cfg 阈值、置计数为0 */
    void begin();
    /**
     * @brief 周期判定入口（每采样周期调用一次）
     * @param o2 当前O2 %VOL（无效请传 -1）
     * @param co2 当前CO2 mg/m³（无效请传 -1）
     * @param press 当前压力 MPa（无效请传 -1）
     * @return 无 */
    void evaluate(float o2, float co2, float press);
    /** @brief 当前报警级别 */
    AlarmLevel level() const { return _level; }
    /** @brief 当前报警原因位掩码 */
    uint8_t reasonMask() const { return _reason; }
    /** @brief 是否有任一报警（Level>=PRE? 用于主控判断：返回reason!=0） */
    bool any() const { return _reason != RS_NONE; }
    /** @brief 正式报警(ACTIVE)状态：用于继电器/全屏切换 */
    bool activeConfirmed() const { return _level == ALM_ACTIVE; }
    /** @brief 一级预警状态：用于蜂鸣器立即启动 */
    bool preAlert() const { return _level >= ALM_PRE; }
    /** @brief 最近一次触发原因描述（静态缓冲，用于USB输出） */
    const char *lastReasonText(float &val, float &th);
    /** @brief 注入模拟数据供自检使用 */
    void inject(float o2, float co2, float press);

private:
    /* 各参数连续超阈计数（窗口内未确认） */
    uint8_t _cnt_o2low, _cnt_o2high, _cnt_co2, _cnt_plow, _cnt_phigh;
    AlarmLevel _level;
    uint8_t   _reason;
    /* 最近触发描述缓存 */
    char     _text[32];
    float    _val, _th;

    /* 单参数判定执行 */
    bool evalParam(bool exceed, bool inRelease,
                   uint8_t &cnt, uint8_t confirm);
};

extern Alarm g_alarm;   /*!< 全局单例 */

#endif /* __ALARM_H__ */