/**
 * @file relay.cpp
 * @brief 四路继电器联动实现。
 */
#include "relay.h"
#include "alarm.h"

Relay g_relay;   /*!< 全局实例 */

/** @brief 四路输出引脚（顺序 = CH1..CH4） */
static const uint8_t kRelayPins[] = {
    PIN_RELAY_CH1, PIN_RELAY_CH2
#if (RELAY_CH_NUM >= 3u)
    , PIN_RELAY_CH3
#endif
#if (RELAY_CH_NUM >= 4u)
    , PIN_RELAY_CH4
#endif
};

/**
 * @brief 每路的触发条件位掩码（改这里即可调整联动策略）
 * @remark 位定义见 alarm.h 的 AlarmReason；填 0 表示该路不参与自动联动。
 *   CH1 氧气进气电磁阀：缺氧(O2<19.5%)时开阀补氧
 *   CH2 CO2进气电磁阀 ：CO2超标时开阀进气稀释
 *   CH3 涡轮风扇       ：CO2超标时排风
 *   CH4 箱体泄压阀     ：0 = 暂不动作（压力传感器未安装）
 */
static const uint8_t kRelayMask[] = {
    (uint8_t)(RS_O2_LOW),                                          /* CH1 氧气阀 */
    (uint8_t)(RS_CO2_HIGH)
#if (RELAY_CH_NUM >= 3u)
    , (uint8_t)(RS_CO2_HIGH)                                       /* CH3 涡轮风扇 */
#endif
#if (RELAY_CH_NUM >= 4u)
    , (uint8_t)RS_NONE                                             /* CH4 泄压阀 */
#endif
};

/**
 * @brief 初始化：四路置输出并全部释放
 */
void Relay::begin() {
    for (uint8_t i = 0; i < RELAY_CH_NUM; i++) {
        pinMode(kRelayPins[i], OUTPUT);
        digitalWrite(kRelayPins[i], LOW);      /* 高电平吸合，低=释放 */
        _ch[i].on         = false;
        _ch[i].holding    = false;
        _ch[i].hold_until = 0;
    }
}

/**
 * @brief 周期驱动：每路独立判定 + 解除后保持 RELAY_HOLD_MS
 * @param reasonMask 确认报警原因位掩码
 * @param now 当前毫秒
 */
void Relay::update(uint8_t reasonMask, uint32_t now) {
    for (uint8_t i = 0; i < RELAY_CH_NUM; i++) {
        ChState &c = _ch[i];
        bool want = (kRelayMask[i] != 0u) && ((reasonMask & kRelayMask[i]) != 0u);

        if (want) {
            if (!c.on) {
                c.on = true;
                digitalWrite(kRelayPins[i], HIGH);   /* 高电平吸合 */
            }
            c.holding = false;
            continue;
        }
        if (!c.on) { c.holding = false; continue; }   /* 本来就没吸合 */

        if (!c.holding) {                              /* 刚解除 → 进入保持期 */
            c.holding    = true;
            c.hold_until = now + RELAY_HOLD_MS;
            continue;
        }
        if ((int32_t)(now - c.hold_until) >= 0) {      /* 保持到期 → 释放 */
            c.on      = false;
            c.holding = false;
            digitalWrite(kRelayPins[i], LOW);
        }
    }
}

/**
 * @brief 指定通道是否吸合
 * @param ch 通道号 0~3
 */
bool Relay::isOn(uint8_t ch) const {
    if (ch >= RELAY_CH_NUM) return false;
    return _ch[ch].on;
}
