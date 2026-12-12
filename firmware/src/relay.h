/**
 * @file relay.h
 * @brief 四路继电器联动：每路独立触发条件、高电平吸合、解除后各保持 RELAY_HOLD_MS(≥5s)。
 */
#ifndef __RELAY_H__
#define __RELAY_H__

#include <Arduino.h>
#include "config.h"

class Relay {
public:
    /** @brief 初始化：四路引脚置输出并全部释放 */
    void begin();
    /**
     * @brief 周期驱动（主循环高频调用）
     * @param reasonMask 当前确认报警的原因位掩码（alarm.h 的 AlarmReason 组合）
     * @param now 当前毫秒
     * @remark 每路按 kRelayMask 表独立判断：命中→吸合；不再命中→保持 5s 后释放
     */
    void update(uint8_t reasonMask, uint32_t now);
    /** @brief 指定通道当前是否吸合（0~3，默认通道1=总报警联动） */
    bool isOn(uint8_t ch = 0u) const;
    /** @brief 通道总数 */
    uint8_t count() const { return RELAY_CH_NUM; }

private:
    struct ChState {
        bool     on;         /*!< 当前吸合 */
        bool     holding;    /*!< 处于解除后的保持期 */
        uint32_t hold_until; /*!< 保持到期时刻 */
    };
    ChState _ch[RELAY_CH_NUM];
};

extern Relay g_relay;   /*!< 全局单例 */

#endif /* __RELAY_H__ */
