/**
 * @file co2_sensor.cpp
 * @brief CO2 传感器通信与解析实现（USART2）。
 *
 * 实物为三合一(TVOC/甲醛/CO2) 2C E4 约 1s 主动推帧模组，通信角色是"只收不查"：
 *  1) 主路径：固定 9600-8N1 纯监听 2C E4 9 字节推帧，解析 CO₂=[6..7]。
 *  2) 不做多档波特率探测：该协议只有 8 位累加和校验，错误波特率下的码流杂讯
 *     可能凑出"一帧合法"，把档位锁错，风险大于收益。
 *  3) MH-Z19 兼容降级：仅在连续 CO2_QUERY_SILENT_MS 收不到任何有效帧时发一次
 *     查询(FF 01 86 ...)，收到推帧即永久停发，避免向正常推帧的总线反复灌查询帧。
 *  4) 上电测 RX 空闲电平（低=线被拉死/未供电/接错），作为物理层诊断。
 *  5) 修复原中值滤波排序写错的问题（tmp[j+1]=tmp[j] 后再赋 t，等于没排序）。
 *
 * 单位：ppm × 1.964 → mg/m³（标准状况）。
 */
#include "co2_sensor.h"
#include <string.h>
#include <HardwareSerial.h>

/* CO2 串口对象: STM32=Serial3(USART3), ESP32=Serial2(IO40/41) */
#if defined(ARDUINO_ARCH_ESP32)
#define CO2_UART  Serial2
#else
#define CO2_UART  Serial3
#endif

CO2Sensor g_co2;   /*!< 全局实例 */

/**
 * @brief 以指定波特率重新打开 CO2 串口
 * @param baud 波特率
 */
void CO2Sensor::openAt(uint32_t baud) {
    if (_baud != 0u) CO2_UART.end();
#if defined(ARDUINO_ARCH_ESP32)
    CO2_UART.begin(baud, SERIAL_8N1, PIN_CO2_RX, PIN_CO2_TX);
#else
    /* USART3 部分重映射到 PC10(TX)/PC11(RX)：必须在 begin() 之前设置引脚 */
    CO2_UART.setTx(PIN_CO2_TX);
    CO2_UART.setRx(PIN_CO2_RX);
    CO2_UART.begin(baud);
#endif
    _baud = baud;
    drainRx();
}

/** @brief 丢弃串口接收缓冲中的残留字节 */
void CO2Sensor::drainRx() {
    while (CO2_UART.available()) (void)CO2_UART.read();
}

/**
 * @brief 初始化：物理层电平检查 → 波特率自适应 → 复位解析/滤波状态
 */
void CO2Sensor::begin() {
    _n = 0;
    _expect = 0;
    _proto = 0;
    _frameCount = 0;
    _errCount = 0;
    _raw_len = 0;
    _histN = 0;
    _value = 0.0f;
    _online = false;
    _new_frame = false;
    _noiseN = 0;
    _rxBytes = 0;
    _last_valid_at = 0;
    _baud = 0;
    _idle_high = true;
    _next_query_at = millis();
    _query_sent_at = 0;
    _awaiting = false;

#if defined(ARDUINO_ARCH_ESP32)
    /* RX 空闲电平：UART 空闲应为高；读到低说明该线被拉死/模组未供电/接错 */
    pinMode(PIN_CO2_RX, INPUT_PULLUP);
    delayMicroseconds(200);
    _idle_high = (digitalRead(PIN_CO2_RX) != 0);
#endif

    /* 固定 9600-8N1：实物为三合一 2C E4 推帧模组，出厂默认波特率。
     * 不做多档探测 —— 推帧协议只有 8 位累加和校验，错误波特率下的杂讯可能
     * 凑出"一帧合法"而锁错档位，反而比固定默认值更危险。 */
    openAt(CO2_USART_BAUD);

    _noiseN = 0;
    /* 先纯监听推帧；连续 CO2_QUERY_SILENT_MS 无有效帧才发一次 MH-Z19 查询 */
    _next_query_at = millis() + CO2_QUERY_SILENT_MS;
}

/**
 * @brief 发送 MH-Z19 读浓度查询帧：FF 01 86 00 00 00 00 00 79
 * @remark 仅作为"未识别协议且长期无帧"时的降级手段；确认推帧(2C E4)后不再发送
 */
void CO2Sensor::sendMzQuery() {
    static const uint8_t cmd[9] = {
        0xFFu, 0x01u, 0x86u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x79u
    };
    CO2_UART.write(cmd, sizeof(cmd));
    CO2_UART.flush();
    _query_sent_at = millis();
    _awaiting = true;
    /* 必须推进下次查询时刻，否则等待应答期间每个主循环都会重发，把总线打满 */
    _next_query_at = _query_sent_at + CO2_QUERY_PERIOD_MS;
}

/**
 * @brief 非阻塞周期驱动：查询调度 + 接收解析 + 在线判定
 * @param now 当前毫秒
 */
void CO2Sensor::update(uint32_t now) {
    /* ---- 1. 查询策略：推帧流持续则只收不查，推帧中断则恢复查询兜底 ----
     *  实测: 三合一模组上电先广播约 3 帧自检数据(全零)后转入问答模式等待
     *  主机查询，若无人发查询则永久静默。因此：
     *   推帧流持续(_proto==2 且 CO2_QUERY_SILENT_MS 内有帧) → 纯监听；
     *   推帧中断(_proto==2 但超时无帧)或未识别(_proto==0)
     *     → 按 CO2_QUERY_SILENT_MS 周期发 MH-Z19 查询试探；
     *   _proto==1(MH-Z19) → 按 CO2_QUERY_PERIOD_MS 周期查询。 */
    bool pushing = (_proto == 2u) && (_last_valid_at != 0u) &&
                   ((uint32_t)(now - _last_valid_at) < CO2_QUERY_SILENT_MS);
    if (!pushing && !_awaiting && (int32_t)(now - _next_query_at) >= 0) {
        sendMzQuery();
    }
    if (_awaiting && (uint32_t)(now - _query_sent_at) >= CO2_QUERY_TIMEOUT_MS) {
        _awaiting = false;
        _next_query_at = now + ((_proto == 1u) ? CO2_QUERY_PERIOD_MS : CO2_QUERY_SILENT_MS);
    }

    /* ---- 2. 接收字节流 → 帧状态机 ---- */
    while (CO2_UART.available()) {
        _rxBytes++;
        feedByte((uint8_t)CO2_UART.read());
    }

    /* ---- 3. 在线判定 ---- */
    _online = (_last_valid_at != 0u) && ((uint32_t)(now - _last_valid_at) < CO2_OFFLINE_MS);
}

/** @brief 记录一个被丢弃的原始字节（8字节环形缓存，调试输出用） */
void CO2Sensor::pushNoise(uint8_t b) {
    for (uint8_t i = 0; i < 7u; i++) _noise[i] = _noise[i + 1];
    _noise[7] = b;
    _noiseN = 8;
}

/**
 * @brief 帧状态机：按帧头自动区分 MH-Z19(FF 86) 与 三合一(2C E4)
 * @param b 原始字节
 */
void CO2Sensor::feedByte(uint8_t b) {
    if (_n == 0) {
        if (b == MHZ19_HDR0 || b == GAS3IN1_HDR0) {
            _buf[0] = b;
            _n = 1;
        } else {
            pushNoise(b);
        }
        return;
    }
    if (_n == 1) {
        bool mz = (_buf[0] == MHZ19_HDR0 && b == MHZ19_HDR1);
        bool sc = (_buf[0] == GAS3IN1_HDR0 && b == GAS3IN1_HDR1);
        if (mz) {
            _buf[1] = b; _n = 2; _expect = MHZ19_FRAME_LEN;
        } else if (sc) {
            _buf[1] = b; _n = 2; _expect = GAS3IN1_FRAME_LEN;
        } else {
            pushNoise(b);
            if (b == MHZ19_HDR0 || b == GAS3IN1_HDR0) { _buf[0] = b; _n = 1; }
            else                                      { _n = 0; }
        }
        return;
    }

    _buf[_n++] = b;
    if (_n < _expect) return;

    /* ---- 整帧收满 → 校验 ---- */
    if (frameValid()) {
        _frameCount++;
        _proto = (_buf[0] == MHZ19_HDR0) ? 1u : 2u;
        _raw_len = _expect;
        memcpy(_last_raw, _buf, _expect);
        _new_frame = true;
        handleFrame();
        _last_valid_at = millis();
        _awaiting = false;
        _next_query_at = millis() + CO2_QUERY_PERIOD_MS;
    } else {
        _errCount++;
        for (uint8_t i = 0; i < _expect; i++) pushNoise(_buf[i]);
    }
    _n = 0;
}

/**
 * @brief 校验当前帧
 * @remark 2C E4: 前8字节累加 & 0xFF == 第9字节（普通累加和）
 *         MH-Z19: (0x100 - (B1..B7 累加)) & 0xFF == 第9字节（B0=0xFF 不参与）
 */
bool CO2Sensor::frameValid() {
    if (_buf[0] == GAS3IN1_HDR0) {
        uint16_t sum = 0;
        for (uint8_t i = 0; i < 8u; i++) sum += _buf[i];
        if ((uint8_t)sum != _buf[8]) return false;
        /* 8 位累加和只有 1/256 的偶然命中率，再加量程合理性门限，
         * 防止错误波特率/杂讯被误当成有效推帧 */
        uint16_t ppm = (uint16_t)(((uint16_t)_buf[6] << 8) | _buf[7]);
        return (ppm <= 10000u);
    }
    if (_buf[0] == MHZ19_HDR0) {
        uint16_t sum = 0;
        for (uint8_t i = 1; i <= 7u; i++) sum += _buf[i];
        uint8_t cs = (uint8_t)((0x100u - sum) & 0xFFu);
        return (cs == _buf[8]);
    }
    return false;
}

/**
 * @brief 有效帧 → ppm → mg/m³
 * @remark MH-Z19: [2..3]=浓度高/低字节；2C E4: [6..7]=CO₂ ppm
 */
void CO2Sensor::handleFrame() {
    uint16_t ppm;
    if (_buf[0] == MHZ19_HDR0) ppm = (uint16_t)(((uint16_t)_buf[2] << 8) | _buf[3]);
    else                       ppm = (uint16_t)(((uint16_t)_buf[6] << 8) | _buf[7]);
    pushValid((float)ppm * CO2_PPM_TO_MG_M3);
}

/**
 * @brief 范围过滤(0~10000mg/m³) + 滑动中值滤波(窗口5)
 * @param raw_mgm3 校验通过后的原始 mg/m³ 值
 */
void CO2Sensor::pushValid(float raw_mgm3) {
    if (raw_mgm3 < 0.0f || raw_mgm3 > CO2_RANGE_MAX) return;
    if (_histN < MEDIAN_WINDOW) {
        _hist[_histN++] = raw_mgm3;
    } else {
        for (uint8_t i = 0; i < MEDIAN_WINDOW - 1; i++) _hist[i] = _hist[i + 1];
        _hist[MEDIAN_WINDOW - 1] = raw_mgm3;
    }
    if (_histN >= 3) {
        float tmp[MEDIAN_WINDOW];
        memcpy(tmp, _hist, _histN * sizeof(tmp[0]));   /* 只拷贝已填充的有效样本 */
        for (uint8_t i = 0; i < _histN - 1; i++)       /* 只排序有效样本，未填满窗不参与 */
            for (uint8_t j = 0; j < _histN - 1 - i; j++)
                if (tmp[j] > tmp[j + 1]) {
                    float t = tmp[j];
                    tmp[j] = tmp[j + 1];
                    tmp[j + 1] = t;                    /* 原实现把 t 赋回 tmp[j+1]，等于没交换 */
                }
        _value = tmp[_histN / 2];                      /* 有效样本的中位数(奇数个精确) */
    } else {
        _value = raw_mgm3;
    }
}
