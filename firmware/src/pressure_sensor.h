/**
 * @file pressure_sensor.h
 * @brief 压力表模块：MPX5700AP (0~0.6MPa) 模拟ADC读取、线性标定、过压/欠压报警配合。
 *        供电与传感器共用 PA1 门控（间歇供电，唤醒时量一次即断）。
 */
#ifndef __PRESSURE_SENSOR_H__
#define __PRESSURE_SENSOR_H__

#include <Arduino.h>
#include "config.h"

/* MPX5700AP 信号链参数
 *  Vout = VS × (0.2 + 0.6·P/Pfs), Pfs = 0.6MPa, VS = 实测5V
 *  分压 150k→100k: ρ = 100/(150+100) = 0.4
 *  →  Vadc = Vout·ρ ; P(MPa) = (Vadc/ρ)/VS − 0.2
 *  使用大气零点标定: P = (Vadc − Vadc0)/(VS·ρ)              */
#define PSENS_ADC_DIV       0.4f   /*!< 分压系数 */
#define PSENS_PFS_MPA       0.6f   /*!< 满量程压力 */
#define PSENS_VOUT_K0       0.2f   /*!< 传输特性截距(比例) */

class PressureSensor {
public:
    /** @brief 初始化：置零位默认值（来自Flash或默认公式） */
    void begin();
    /**
     * @brief 读一次压力（5次采样取平均，非阻塞: 一次调用内完成ADC轮询）
     * @param vdd_mv 当前实测 VDD(mV)（由 power_monitor 提供）
     * @return 压力值 MPa；采样失败返回 -1.0f
     */
    float readOnce(float vdd_mv);
    /**
     * @brief 大气零点标定（自检/上电时接大气调用）
     * @param vdd_mv 当前实测 VDD(mV)
     * @return 是否成功（成功会写回全局配置并触发Flash保存）
     */
    bool calibrateZero(float vdd_mv);
    /** @brief 最近一次压力 MPa */
    float pressure() const { return _press; }
    /** @brief 最近一次ADC原始值 */
    uint16_t lastRaw() const { return _raw; }
    /** @brief 压力是否有效（在范围内） */
    bool valid() const { return _press >= 0.0f && _press <= PRESSURE_RANGE_MAX; }

private:
    float    _press;
    uint16_t _raw;
    float    _vdd;              /*!< 最近一次换算用VDD,mV */
    uint16_t _zero_raw;         /*!< 标定零点(原始计数) */
    uint16_t readAverage(uint8_t times);  /*!< 多次ADC取平均 */
};

extern PressureSensor g_press;   /*!< 全局单例 */

#endif /* __PRESSURE_SENSOR_H__ */