/**
 * @file alarm.cpp
 * @brief 报警判定实现。两级结构设计说明（与200ms延迟兼顾）：
 *   - Level1(预警)：单次采样超阈即置 ALM_PRE，主循环立即驱动蜂鸣器。
 *     从"该次浓度更新完成"到"蜂鸣器输出"只差一个主循环周期(<10ms)，
 *     实测路径 ≪200ms，满足报警触发延迟指标。
 *   - Level2(确认)：同一参数连续 ALARM_CONFIRM_COUNT(3) 次超阈才置
 *     ALM_ACTIVE，此时才吸合继电器/OLED反白/2Hz闪烁。
 *     3×@500ms≈1.5s 窗口滤掉瞬时毛刺，但蜂鸣器在第一级已响，
 *     因此"快+稳"两者兼得。
 */
#include "alarm.h"
#include <string.h>
#include <stdio.h>

Alarm g_alarm;   /*!< 全局实例 */

/**
 * @brief 初始化：阈值来自 g_cfg（Flash 加载后的运行时配置）
 */
void Alarm::begin() {
    _cnt_o2low = _cnt_o2high = _cnt_co2 = _cnt_plow = _cnt_phigh = 0;
    _level  = ALM_NONE;
    _reason = RS_NONE;
    _text[0] = '\0';
    _val = 0.0f; _th = 0.0f;
    /* 阈值无效时回退默认值（防止Flash损坏导致判定失效） */
    if (g_cfg.o2_min <= 0.0f) g_cfg.o2_min = O2_ALARM_MIN;
    if (g_cfg.o2_max <= 0.0f) g_cfg.o2_max = O2_ALARM_MAX;
    if (g_cfg.co2_max <= 0.0f) g_cfg.co2_max = CO2_ALARM_MAX;
    if (g_cfg.press_low <= 0.0f) g_cfg.press_low = PRESS_ALARM_LOW;
    if (g_cfg.press_high <= 0.0f) g_cfg.press_high = PRESS_ALARM_HIGH;
}

/**
 * @brief 单参数计数-确认状态机
 * @param exceed       本次采样是否超阈
 * @param inRelease    是否回到解除带（回差内，清零计数）
 * @param cnt          连续超阈计数（引用）
 * @param confirm      确认阈值
 * @return 该参数当前是否已确认报警 */
bool Alarm::evalParam(bool exceed, bool inRelease,
                      uint8_t &cnt, uint8_t confirm) {
    if (exceed) {
        if (cnt < 250) cnt++;                /* 累计（上限防溢出） */
        return cnt >= confirm;
    }
    if (inRelease) {
        cnt = 0;                             /* 回到解除带：清零 */
    }
    /* 在"阈值与解除带之间"的回差带：保留当前计数 → 防止临界抖动 */
    return false;
}

/**
 * @brief 周期判定入口
 * @param o2   O2 %VOL，无效或离线传 -1
 * @param co2  CO2 mg/m³，无效传 -1
 * @param press 压力 MPa，无效传 -1 */
void Alarm::evaluate(float o2, float co2, float press) {
    uint8_t  reason = RS_NONE;
    bool     hasFlag = false;

    /* ---- O2 过低 ---- */
    if (o2 >= 0.0f) {
        bool isLow = evalParam(o2 < g_cfg.o2_min,
                               o2 >= g_cfg.o2_rel_min && o2 <= g_cfg.o2_rel_max,
                               _cnt_o2low, ALARM_CONFIRM_COUNT);
        bool isHi  = evalParam(o2 > g_cfg.o2_max,
                               o2 >= g_cfg.o2_rel_min && o2 <= g_cfg.o2_rel_max,
                               _cnt_o2high, ALARM_CONFIRM_COUNT);
        if (isLow) { reason |= RS_O2_LOW;  hasFlag = true;
                     snprintf(_text, sizeof(_text), "O2过低:%.1f%% (阈%.1f)",
                              o2, g_cfg.o2_min); _val = o2; _th = g_cfg.o2_min; }
        if (isHi)  { reason |= RS_O2_HIGH; hasFlag = true;
                     snprintf(_text, sizeof(_text), "O2过高:%.1f%% (阈%.1f)",
                              o2, g_cfg.o2_max); _val = o2; _th = g_cfg.o2_max; }
    }

    /* ---- CO2 超标 ---- */
    if (co2 >= 0.0f) {
        bool isHi = evalParam(co2 > g_cfg.co2_max,
                              co2 <= g_cfg.co2_rel_max,
                              _cnt_co2, ALARM_CONFIRM_COUNT);
        if (isHi) { reason |= RS_CO2_HIGH; hasFlag = true;
                    snprintf(_text, sizeof(_text), "CO2超标:%.0f (阈%.0f)",
                             co2, g_cfg.co2_max); _val = co2; _th = g_cfg.co2_max; }
    }

    /* ---- 压力 低压/高压 ---- */
    if (press >= 0.0f &&
        press >= 0.0f && press <= PRESSURE_RANGE_MAX) {
        bool lo = evalParam(press < g_cfg.press_low,
                            press >= g_cfg.press_low + 0.02f,
                            _cnt_plow, ALARM_CONFIRM_COUNT);
        bool hi = evalParam(press > g_cfg.press_high,
                            press <= g_cfg.press_high - 0.02f,
                            _cnt_phigh, ALARM_CONFIRM_COUNT);
        if (lo) { reason |= RS_P_LOW;  hasFlag = true;
                  snprintf(_text, sizeof(_text), "压力过低:%.3fMPa (阈%.2f)",
                           press, g_cfg.press_low); _val = press; _th = g_cfg.press_low; }
        if (hi) { reason |= RS_P_HIGH; hasFlag = true;
                  snprintf(_text, sizeof(_text), "压力过高:%.3fMPa (阈%.2f)",
                           press, g_cfg.press_high); _val = press; _th = g_cfg.press_high; }
    }

    /* ---- 汇总级别 ----
     * 一级预警：任一新参数"本次超阈"（未确认也算，蜂鸣器立响）
     *           → 用一个轻量探针：只要有任一参数计数>0 且 reason将要成立 */
    bool anyPre = false;
    if (o2 >= 0.0f) {
        anyPre |= ((_cnt_o2low > 0) || (_cnt_o2high > 0));
    }
    anyPre |= (_cnt_co2 > 0);
    if (press >= 0.0f) anyPre |= ((_cnt_plow > 0) || (_cnt_phigh > 0));

    /* 正式确认态 = 有确认报警 */
    if (reason != RS_NONE) {
        _level  = ALM_ACTIVE;
        _reason = reason;
    } else if (anyPre) {
        _level  = ALM_PRE;
        _reason = RS_NONE;
    } else {
        _level  = ALM_NONE;
        _reason = RS_NONE;
    }
    (void)hasFlag;
}

/**
 * @brief 注入模拟数据（自检用）
 * @param o2 O2模拟值
 * @param co2 CO2模拟值
 * @param press 压力模拟值 */
void Alarm::inject(float o2, float co2, float press) {
    evaluate(o2, co2, press);
}

/**
 * @brief 最近触发原因文本
 * @param val 输出超标值
 * @param th  输出阈值
 * @return 静态文本指针 */
const char *Alarm::lastReasonText(float &val, float &th) {
    val = _val; th = _th;
    return _text;
}