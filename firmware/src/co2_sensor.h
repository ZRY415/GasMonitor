/**
 * @file co2_sensor.h
 * @brief CO2 传感器模块（USART2）。
 *
 * 兼容两类模组（自动识别帧头，无需配置）：
 *  - MH-Z19 系列 NDIR：主机每 1s 发读浓度查询，模组回 9 字节 FF 86 HI LO ... 帧；
 *  - 三合一(TVOC/甲醛/CO2)：2C E4 9 字节主动推帧，主机只收不查。
 * 两种帧均可解析，ppm → mg/m³ 换算后进入中值滤波与在线判定。
 */
#ifndef __CO2_SENSOR_H__
#define __CO2_SENSOR_H__

#include <Arduino.h>
#include "config.h"

class CO2Sensor {
public:
    /** @brief 初始化：物理层电平检查 → 波特率自适应 → 复位状态 */
    void begin();
    /**
     * @brief 非阻塞周期驱动（查询调度 + 接收解析）
     * @param now 当前毫秒
     * @return 无 */
    void update(uint32_t now);
    /** @brief 最近有效解析浓度 mg/m³ */
    float value() const { return _value; }
    /** @brief 最近一帧原始字节与长度（调试输出） */
    const uint8_t *lastRaw(uint8_t &len) const { len = _raw_len; return _last_raw; }
    /** @brief 是否有新帧待提取（读后复位） */
    bool newFrame() { bool n = _new_frame; _new_frame = false; return n; }
    /** @brief 在线状态：CO2_OFFLINE_MS 内无有效帧为false */
    bool isOnline() const { return _online; }
    uint16_t validCount() const { return _frameCount; }
    uint16_t errCount()   const { return _errCount; }
    /** @brief 累计收到的原始字节数（含未通过校验的，物理层诊断用） */
    uint32_t rxBytes() const { return _rxBytes; }
    /** @brief 最近被丢弃的原始字节（未同步/校验失败），诊断传感器实际输出 */
    const uint8_t *lastNoise(uint8_t &len) const { len = _noiseN; return _noise; }
    /** @brief 当前 UART 波特率（固定 9600，调试用） */
    uint32_t baud() const { return _baud; }
    /** @brief 上电时 RX 线空闲电平是否为高（低=被拉死/未供电/接错） */
    bool lineIdleHigh() const { return _idle_high; }
    /** @brief 最近一次收到有效帧的协议类型（调试：1=MH-Z19, 2=2C E4 推帧, 0=无） */
    uint8_t protocol() const { return _proto; }

private:
    static const uint8_t FRAME_CAP = 12u;
    uint8_t  _buf[FRAME_CAP];   /*!< 当前帧缓存 */
    uint8_t  _n;                /*!< 已收字节数 */
    uint8_t  _expect;           /*!< 当前帧期望整帧长度（按帧头确定） */
    uint8_t  _proto;            /*!< 最近有效帧协议类型 */
    uint16_t _frameCount;       /*!< 累计有效帧计数 */
    uint16_t _errCount;         /*!< 累计丢弃帧计数 */
    uint8_t  _last_raw[FRAME_CAP];
    uint8_t  _raw_len;
    float    _hist[MEDIAN_WINDOW];
    uint8_t  _histN;
    float    _value;            /*!< mg/m³ */
    bool     _online;
    bool     _new_frame;
    uint8_t  _noise[8];         /*!< 最近丢弃的原始字节环形缓存 */
    uint8_t  _noiseN;           /*!< 噪声缓存字节数 */
    uint32_t _rxBytes;          /*!< 累计原始字节数（物理层诊断） */
    uint32_t _last_valid_at;

    /* ---- 通信自适应 ---- */
    uint32_t _baud;             /*!< 当前 UART 波特率 */
    bool     _idle_high;        /*!< RX 空闲电平(1=高) */
    uint32_t _next_query_at;    /*!< 下次查询时刻（MH-Z19 用） */
    uint32_t _query_sent_at;    /*!< 本次查询发出时刻 */
    bool     _awaiting;         /*!< 是否在等应答 */

    void openAt(uint32_t baud);              /*!< 以指定波特率重新打开串口 */
    void drainRx();                          /*!< 丢弃串口内残留字节 */
    void sendMzQuery();                      /*!< 发送 MH-Z19 读浓度查询 */
    void feedByte(uint8_t b);                /*!< 帧状态机喂入一字节 */
    bool  frameValid();                      /*!< 当前 _buf 是否校验通过 */
    void handleFrame();                      /*!< 有效帧 → ppm → mg/m³ → 滤波 */
    void pushValid(float raw_mgm3);
    void pushNoise(uint8_t b);               /*!< 丢弃字节记入噪声环形缓存 */
};

extern CO2Sensor g_co2;   /*!< 全局单例 */

#endif /* __CO2_SENSOR_H__ */
