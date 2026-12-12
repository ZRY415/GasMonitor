/**
 * @file o2_sensor.h
 * @brief 氧气传感器模块（USART1 驱动 + Modbus-RTU 动态帧长解析）
 */
#ifndef __O2_SENSOR_H__
#define __O2_SENSOR_H__

#include <Arduino.h>
#include "config.h"

/* ==================================================================
 * 氧气传感器类（USART1, 4MZ-HH 系列 Modbus-RTU 协议 9600 8N1）
 * ================================================================== */
class O2Sensor {
public:
    /** @brief 初始化：打开 USART1、复位解析器、配置在线判定 */
    void begin();
    /**
     * @brief 非阻塞周期驱动：查询调度、接收解析、超时/离线判定（主循环每轮调用）
     * @param now 当前毫秒时间 millis()
     * @return 无 */
    void update(uint32_t now);
    /** @brief 立即发送一次查询命令（唤醒后首帧加速用） */
    void forceQuery();
    /** @brief 最近有效解析浓度 %VOL */
    float value() const { return _value; }
    /** @brief 最近原始帧是否已产生新数据（供调试口提取，读后复位） */
    bool newFrame() { bool n = _new_frame; _new_frame = false; return n; }
    /** @brief 最近一帧原始字节与长度（调试输出用） */
    const uint8_t *lastRaw(uint8_t &len) const { len = _raw_len; return _last_raw; }
    /** @brief 在线状态：O2_OFFLINE_MS 内无有效帧为false */
    bool isOnline() const { return _online; }
    /** @brief 有效/丢弃帧统计 */
    uint16_t validCount() const { return _frameCount; }
    uint16_t errCount()   const { return _errCount; }
    /** @brief 最近一次查询到有效帧的响应耗时 ms（调试） */
    uint16_t lastRespMs() const { return _last_resp_ms; }
    /** @brief 累计收到的原始字节数（含未通过校验的，物理层诊断用） */
    uint32_t rxBytes() const { return _rxBytes; }
    /** @brief 最近被丢弃的原始字节（未同步/校验失败），诊断传感器实际输出 */
    const uint8_t *lastNoise(uint8_t &len) const { len = _noiseN; return _noise; }
    /** @brief 当前锁定的 UART 波特率（自适应探测结果，调试用） */
    uint32_t baud() const { return _baud; }
    /** @brief 上电自适应是否命中（false=按默认 9600 运行） */
    bool probeOk() const { return _probe_ok; }
    /** @brief 上电时 RX 线空闲电平是否为高（UART 空闲应为高；低=被拉死/未供电/接错） */
    bool lineIdleHigh() const { return _idle_high; }
    /** @brief 最近一帧的状态字（寄存器5）：0=预热 1=正常 0x0F=通信故障 */
    uint16_t statusWord() const { return _status; }
    /** @brief 最近一帧的量程值（寄存器4） */
    uint16_t fullRange() const { return _range; }
    /** @brief 最近一帧的气体类型码（寄存器8）：67=O2 */
    uint16_t gasType() const { return _gastype; }
    /** @brief 最近一帧的单位编码（寄存器0 bit15-12）：4=%VOL */
    uint8_t unitCode() const { return _unit; }
    /** @brief 最近一帧的小数位编码（寄存器0 bit11-8）：0/4/8/C = 0/1/2/3 位小数 */
    uint8_t decDigits() const { return _dec; }

    /** @brief 传感器自身休眠命令（若支持；宏关闭则空操作） */
    void sendSleepCmd();
    /** @brief 传感器唤醒命令 */
    void sendWakeCmd();
    /** @brief 是否运行在查询模式 */
    bool activeMode() const { return O2_QUERY_ACTIVE; }

private:
    /* Modbus-RTU 接收状态机（帧长由应答第3字节动态给出，CRC16 校验，O2 专用）。
     * 应答最长按读10寄存器(25字节=3+20+2)预留，并对任意从站地址/任意字节数锁帧。 */
    static const uint8_t RX_CAP = 32u;
    uint8_t  _rxb[RX_CAP];          /*!< 应答接收缓冲（地址+功能码+字节数+数据+CRC） */
    uint8_t  _rxn;                  /*!< 已收字节数 */
    uint8_t  _expect;               /*!< 当前帧期望总长（3+字节数+2） */
    uint16_t _frameCount;           /*!< 累计有效帧计数 */
    uint16_t _errCount;             /*!< 累计丢弃帧计数 */
    uint32_t _rxBytes;              /*!< 累计原始字节数（物理层诊断） */
    uint8_t  _noise[8];             /*!< 最近丢弃的原始字节环形缓存 */
    uint8_t  _noiseN;               /*!< 噪声缓存字节数 */
    float   _hist[MEDIAN_WINDOW];   /*!< 滑动窗（原始有效值） */
    uint8_t _histN;
    float   _value;                 /*!< 中值滤波后浓度 %VOL */
    bool    _online;
    bool    _new_frame;
    uint8_t _last_raw[RX_CAP];
    uint8_t _raw_len;
    uint32_t _next_query_at;
    uint32_t _query_sent_at;
    bool    _awaiting;
    uint32_t _last_valid_at;
    uint16_t _last_resp_ms;

    /* ---- 通信自适应 ---- */
    uint32_t _baud;                 /*!< 当前 UART 波特率 */
    bool     _probe_ok;             /*!< 上电探测是否命中 */
    bool     _baud_saved;           /*!< 波特率已落盘标志（防 NVS 反复写） */
    bool     _idle_high;            /*!< RX 空闲电平(1=高) */
    uint32_t _boot_at;              /*!< 上电时刻（模式兜底计时） */
    uint32_t _last_recover_at;      /*!< 上次发送模式切换命令时刻 */
    uint8_t  _recover_count;        /*!< 已发送模式切换命令次数 */
    uint8_t  _unit;                 /*!< 最近帧单位编码(寄存器0 bit15-12) */
    uint8_t  _dec;                  /*!< 最近帧小数位编码(寄存器0 bit11-8) */
    uint16_t _status;               /*!< 最近帧状态字(寄存器5) */
    uint16_t _range;                /*!< 最近帧量程(寄存器4) */
    uint16_t _gastype;              /*!< 最近帧气体类型(寄存器8) */

    void openAt(uint32_t baud);              /*!< 以指定波特率重新打开串口 */
    void drainRx();                          /*!< 丢弃串口内残留字节 */
    void sendQuery(uint16_t start, uint16_t count); /*!< 发送 Modbus 读寄存器命令 */
    bool probeAt(uint32_t baud, uint16_t start, uint16_t count); /*!< 单波特率探测 */
    void sendPassiveModeCmd();               /*!< 简易协议2.5: 切回被动查询(标准Modbus) */
    void feedByte(uint8_t b);                /*!< Modbus 接收状态机喂入一字节 */
    void parseFrame(uint8_t n);              /*!< 解析 _rxb: 寄存器0单位/小数位 + 寄存器1浓度 */
    void pushValid(float raw);               /*!< 范围过滤 + 滑动中值滤波 */
    void pushNoise(uint8_t b);               /*!< 记录被丢弃的原始字节（诊断） */
    void pushNoiseFrame(const uint8_t *buf, uint8_t n); /*!< 记录整帧丢弃字节 */
};

extern O2Sensor g_o2;   /*!< 全局单例 */

#endif /* __O2_SENSOR_H__ */