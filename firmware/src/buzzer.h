/**
 * @file buzzer.h
 * @brief 蜂鸣器模块：低电平有效（有源）；宏切换为无源时用 tone() 输出1kHz。
 *        支持: 报警持续鸣响、低电量每30s短响、静音输出。
 */
#ifndef __BUZZER_H__
#define __BUZZER_H__

#include <Arduino.h>
#include "config.h"

class Buzzer {
public:
    /** @brief 初始化：IO为上拉输出并置静音（关） */
    void begin();
    /**
     * @brief 周期驱动
     * @param alarmSound 需要持续报警音
     * @param lowBattBeep 低电量提示蜂鸣（内部30s节拍化）
     * @param now 当前毫秒
     * @return 无 */
    void update(bool alarmSound, bool lowBattBeep, uint32_t now);
    /** @brief 立即鸣响一次（自检/调试用） */
    void beepOnce(uint16_t ms);
    /** @brief 静音 */
    void off();

private:
    uint32_t _next_lowbeep_at;
    void     setOn(bool on_);
};

extern Buzzer g_buzzer;   /*!< 全局单例 */

#endif /* __BUZZER_H__ */