/**
 * @file buzzer.cpp
 * @brief 蜂鸣器实现：
 *   - 有源（默认）：低电平=LOW鸣响
 *   - 无源（BUZZER_PASSIVE=1）：tone(PIN,1000) 输出1kHz方波
 */
#include "buzzer.h"

Buzzer g_buzzer;   /*!< 全局实例 */

/**
 * @brief 初始化：置为关闭状态
 */
void Buzzer::begin() {
    pinMode(PIN_BUZZER, OUTPUT);
    off();
    _next_lowbeep_at = 0;
}

/**
 * @brief 底层开关实现（按蜂鸣器类型分化）
 * @param on_ true=鸣响 */
void Buzzer::setOn(bool on_) {
#if BUZZER_PASSIVE
    if (on_) tone(PIN_BUZZER, BUZZER_ALARM_FREQ);   /* 无源: 1kHz方波 */
    else     noTone(PIN_BUZZER);
#else
    digitalWrite(PIN_BUZZER, on_ ? (BUZZER_ACTIVE_LOW ? LOW : HIGH)
                                : (BUZZER_ACTIVE_LOW ? HIGH : LOW));
#endif
}

/**
 * @brief 周期驱动：报警持续音优先；低电量为30s节拍短响（被报警覆盖）
 * @param alarmSound 报警持续音请求
 * @param lowBattBeep 低电量请求
 * @param now 当前毫秒 */
void Buzzer::update(bool alarmSound, bool lowBattBeep, uint32_t now) {
    static uint32_t beepStart = 0;

    if (alarmSound) {                     /* 报警 → 连续鸣响 */
        setOn(true);
        return;
    }
    if (lowBattBeep) {                    /* 低电量 → 每30s短响200ms */
        if ((int32_t)(now - _next_lowbeep_at) >= 0) {
            setOn(true);
            beepStart = now;
            _next_lowbeep_at = now + BATT_LOW_BEEP_MS;
        } else if ((int32_t)(now - beepStart) >= 200 && beepStart != 0) {
            setOn(false);
            beepStart = 0;
        }
        return;
    }
    setOn(false);                         /* 无请求 → 静音 */
}

/**
 * @brief 立即短鸣一次
 * @param ms 鸣响时长 */
void Buzzer::beepOnce(uint16_t ms) {
    setOn(true);
    delay(ms > 10 ? ms : 10);             /* 此处阻塞仅限自检/调试场景，见README */
    setOn(false);
}

/**
 * @brief 静音 */
void Buzzer::off() { setOn(false); }