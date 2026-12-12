/**
 * @file pressure_sensor.cpp
 * @brief 压力表实现：PA6 ADC 5次平均、线性换算（含大气零点标定）。
 */
#include "pressure_sensor.h"

PressureSensor g_press;   /*!< 全局实例 */

/**
 * @brief 初始化压力表：零点默认由 g_cfg 提供（来自Flash或出厂值）
 */
void PressureSensor::begin() {
    _press = 0.0f;
    _raw   = 0;
    _vdd   = 3300.0f;
    _zero_raw = (g_cfg.press_zero_raw != 0) ? g_cfg.press_zero_raw : 0u;
}

/**
 * @brief 多次ADC采样取平均
 * @param times 采样次数
 * @return 平均原始值：STM32=12bit计数; ESP32=分压节点毫伏; 超时返回 0xFFFF */
uint16_t PressureSensor::readAverage(uint8_t times) {
#if defined(ARDUINO_ARCH_ESP32) && !PRESSURE_SENSOR_EN
    (void)times;   /* 本机无压力传感器: 恒返回超时码 → valid()=false → 不参与报警 */
    return 0xFFFFu;
#else
    uint32_t sum = 0;
    uint8_t  ok  = 0;
    for (uint8_t i = 0; i < times; i++) {
#if defined(ARDUINO_ARCH_ESP32)
        uint32_t v = adcReadRaw(PIN_ADC_PRESSURE);   /* ESP32: 校准mV */
#else
        uint32_t v = adcReadRaw(6u);                 /* PA0=ch0, PA6=ch6 */
#endif
        if (v != 0xFFFFu) { sum += v; ok++; }
    }
    if (ok == 0u) return 0xFFFFu;
    return (uint16_t)(sum / ok);
#endif
}

/**
 * @brief 读一次压力（5次平均），换算 MPa
 * @param vdd_mv 实测VDD
 * @return 压力MPa，失败返回-1.0f
 * @remark P = (Vadc − Vadc0) / (VS × ρ)
 */
float PressureSensor::readOnce(float vdd_mv) {
    _vdd = vdd_mv;     /* ESP32分支传入恒为3300(ADC自带校准不依赖VDD); STM32为实测值 */
    (void)_vdd;
    _raw = readAverage(5u);
    if (_raw == 0xFFFFu) { _press = -1.0f; return _press; }
#if defined(ARDUINO_ARCH_ESP32)
    float vadc = (float)_raw;                          /* 已是分压节点 mV(IO2) */
#else
    float vadc = (float)_raw * _vdd / 4095.0f;         /* PA6分压后电压 mV */
#endif
    float vs   = _vdd / 1000.0f;                       /* 实测5V轨≈VDD除外: MPX由5V供电，见说明 */
    /* 说明: MPX5700AP 由 5V 轨供电，其 Vout ∝ VS(5V)。
     * 本板 5V 无独立分压端口(PA0被电池占用)，故按标称5.0V 估算（误差<3%），
     * 若需精确，请将 MPX 供电改为经 LDO 稳压并在代码中以5.0V代入。 */
    (void)vs;
    float vout = vadc / PSENS_ADC_DIV;                 /* 还原Vout(mV) */
    float vsx  = 5000.0f;                              /* MPX 供电 5V(标称) */
    float p = (vout / vsx - PSENS_VOUT_K0);            /* P(MPa) = Vout/VS − 0.2 */
    /* 应用大气零点标定（差分修正）：P' = P − P@zero */
    if (_zero_raw != 0u) {
        float vz = (float)_zero_raw * _vdd / 4095.0f / PSENS_ADC_DIV;
        float pz = (vz / vsx - PSENS_VOUT_K0);
        p -= pz;                                       /* 扣除零点偏移 */
    }
    if (p < 0.0f) p = 0.0f;
    _press = p;
    return _press;
}

/**
 * @brief 大气零点标定（接大气时调用）
 * @param vdd_mv 实测VDD
 * @return 成功(写回g_cfg并请求保存)
 */
bool PressureSensor::calibrateZero(float vdd_mv) {
    _raw = readAverage(8u);
    if (_raw == 0xFFFFu) return false;
    _vdd = vdd_mv;
    g_cfg.press_zero_raw = _raw;
    return true;
}