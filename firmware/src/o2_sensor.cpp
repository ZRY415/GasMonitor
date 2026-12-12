/**
 * @file o2_sensor.cpp
 * @brief 氧气传感器（4MZ-HH 系列）通信与解析实现。
 *
 * 链路重写要点（针对"完全收不到数据"）：
 *  1) 上电时先测 RX 线空闲电平：UART 空闲必须为高电平，读到低电平说明该线被
 *     拉死/模组未供电/接错，这是软件层能拿到的最直接物理层证据。
 *  2) 波特率自适应：首次上电依次在 9600/19200/38400/57600/115200/4800/2400
 *     发 Modbus 读命令并等待合法 CRC 应答，命中即锁定并写入 NVS；之后启动直接复用。
 *  3) 锁帧不再要求"从站地址==1"：单总线单传感器，只要 [功能码03]+[字节数]+[CRC]
 *     合法就接收，避免模组地址被改后表现为"不出数据"。
 *  4) 应答字节数按动态长度处理（2~27 字节），同时兼容"只读2寄存器"与
 *     datasheet 示例"读10寄存器"的两种应答。
 *  5) 若持续无有效帧，按规格书 2.5 节发 FF 01 01 8B 00 52 ... 把模组从
 *     简易协议/主动上报切回"被动查询(标准 Modbus)"。
 *  6) 非阻塞调度不变：查询周期 500ms、应答超时 300ms、2s 无帧判离线。
 *
 * 协议依据《4MZ-HH 气体传感器模组规格书 v1.40》。
 * 接线：传感器 +、-、R、T → 板 5V、GND、IO39(RX)、IO38(TX)。
 */
#include "o2_sensor.h"
#include <HardwareSerial.h>
#include <string.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <Preferences.h>
#endif

O2Sensor g_o2;   /*!< 全局实例 */

/**
 * @brief Modbus-RTU CRC16（多项式 0xA001，初值 0xFFFF）
 * @param buf 数据区
 * @param len 字节数
 * @return 16位CRC（低字节在前发送）
 */
static uint16_t modbusCrc16(const uint8_t *buf, uint8_t len) {
    uint16_t crc = 0xFFFFu;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t b = 0; b < 8u; b++) {
            if (crc & 0x0001u) crc = (crc >> 1) ^ 0xA001u;
            else               crc >>= 1;
        }
    }
    return crc;
}

#if defined(ARDUINO_ARCH_ESP32)
/** @brief 读取上次探测成功的波特率（0=无记录） */
static uint32_t nvsLoadBaud(const char *key) {
    Preferences p;
    if (!p.begin("gasm", true)) return 0u;
    uint32_t v = p.getUInt(key, 0u);
    p.end();
    return v;
}
/** @brief 保存探测成功的波特率（仅首次命中时写一次，避免磨损 flash） */
static void nvsSaveBaud(const char *key, uint32_t baud) {
    Preferences p;
    if (p.begin("gasm", false)) {
        p.putUInt(key, baud);
        p.end();
    }
}
#endif

/**
 * @brief 以指定波特率重新打开 USART1，并清空残留字节
 * @param baud 波特率
 */
void O2Sensor::openAt(uint32_t baud) {
    if (_baud != 0u) Serial1.end();
#if defined(ARDUINO_ARCH_ESP32)
    Serial1.begin(baud, SERIAL_8N1, PIN_O2_RX, PIN_O2_TX);
#else
    /* 本变体未定义 PIN_SERIAL1_*，需显式指定 USART1 引脚(PA9/PA10) */
    Serial1.setTx(PIN_O2_TX);
    Serial1.setRx(PIN_O2_RX);
    Serial1.begin(baud);
#endif
    _baud = baud;
    drainRx();
}

/** @brief 丢弃串口接收缓冲中的残留字节 */
void O2Sensor::drainRx() {
    while (Serial1.available()) (void)Serial1.read();
}

/**
 * @brief 初始化：物理层电平检查 → 波特率自适应 → 复位解析/滤波状态
 */
void O2Sensor::begin() {
    _rxn = 0;
    _expect = 0;
    _frameCount = 0;
    _errCount = 0;
    _rxBytes = 0;
    _noiseN = 0;
    _histN = 0;
    _value = 0.0f;
    _online = false;
    _new_frame = false;
    _raw_len = 0;
    _query_sent_at = 0;
    _awaiting = false;
    _last_valid_at = 0;
    _last_resp_ms = 0;
    _baud = 0;
    _probe_ok = false;
    _baud_saved = false;
    _idle_high = true;
    _boot_at = millis();
    _last_recover_at = 0;
    _recover_count = 0;
    _unit = 0;
    _dec = 0;
    _status = 0xFFFFu;                 /* 0xFFFF=尚无有效帧 */
    _range = 0;
    _gastype = 0;

#if defined(ARDUINO_ARCH_ESP32)
    /* RX 空闲电平：UART 空闲为高。悬空/未供电时上拉可读到高，被拉死则为低，
     * 该值随 [RAW] 日志一起输出，作为接线/供电的第一判据。 */
    pinMode(PIN_O2_RX, INPUT_PULLUP);
    delayMicroseconds(200);
    _idle_high = (digitalRead(PIN_O2_RX) != 0);
#endif

#if (SENSOR_BAUD_AUTO && defined(ARDUINO_ARCH_ESP32))
    uint32_t saved = nvsLoadBaud("o2baud");
    if (saved != 0u) {
        openAt(saved);                 /* 上次已锁定，直接复用 */
        _probe_ok = true;
        _baud_saved = true;
    } else {
        /* 规格书明确 9600-8N1 + 读10寄存器，先按标准参数探一次；
         * 未命中再逐档换波特率，全部沿用 10 寄存器命令。 */
        if (probeAt(9600u, 0u, 10u)) {
            nvsSaveBaud("o2baud", 9600u);
            _probe_ok = true;
            _baud_saved = true;
        } else {
            static const uint32_t rates[] = {19200u, 38400u, 57600u, 115200u, 4800u, 2400u};
            uint8_t cnt = (uint8_t)(sizeof(rates) / sizeof(rates[0]));
            for (uint8_t i = 0; i < cnt; i++) {
                if (probeAt(rates[i], 0u, 10u)) {
                    nvsSaveBaud("o2baud", rates[i]);
                    _probe_ok = true;
                    _baud_saved = true;
                    break;
                }
            }
        }
        if (!_probe_ok) openAt(O2_USART_BAUD);   /* 探测未命中：回落默认参数 */
    }
#else
    openAt(O2_USART_BAUD);
#endif

    _noiseN = 0;                       /* 探测期的噪声不进入正式诊断 */
    _next_query_at = millis() + O2_QUERY_PERIOD_MS;
}

/**
 * @brief 单波特率探测：发一次读命令，220ms 内是否收到 CRC 合法应答
 * @param baud 波特率
 * @param start 起始寄存器
 * @param count 寄存器数量
 * @return true=收到合法帧
 */
bool O2Sensor::probeAt(uint32_t baud, uint16_t start, uint16_t count) {
    openAt(baud);
    _rxn = 0;
    _expect = 0;
    uint16_t before = _frameCount;
    sendQuery(start, count);
    uint32_t t0 = millis();
    while ((uint32_t)(millis() - t0) < 220u) {
        while (Serial1.available()) {
            _rxBytes++;
            feedByte((uint8_t)Serial1.read());
            if (_frameCount != before) return true;
        }
        delay(1);                      /* 让出 CPU，喂看门狗 */
    }
    return false;
}

/**
 * @brief 发送 Modbus 读保持寄存器命令
 * @param start 起始寄存器地址
 * @param count 寄存器数量
 */
void O2Sensor::sendQuery(uint16_t start, uint16_t count) {
    uint8_t f[8];
    f[0] = (uint8_t)O2_MODBUS_ADDR;
    f[1] = 0x03u;                            /* 功能码：读保持寄存器 */
    f[2] = (uint8_t)(start >> 8);
    f[3] = (uint8_t)(start & 0xFFu);
    f[4] = (uint8_t)(count >> 8);
    f[5] = (uint8_t)(count & 0xFFu);
    uint16_t crc = modbusCrc16(f, 6);
    f[6] = (uint8_t)(crc & 0xFFu);           /* CRC 低位在前 */
    f[7] = (uint8_t)(crc >> 8);
    Serial1.write(f, sizeof(f));
    Serial1.flush();
    _query_sent_at = millis();
    _awaiting = true;
}

/** @brief 立即发送一次查询
 *  @remark 严格按规格书 V1.39 第5节与官方例程：01 03 00 00 00 0A C5 CD
 *          （读 0 起 10 个寄存器，应答 25 字节）。
 *          部分批次的模组只认整块 10 寄存器读取，读 2 个寄存器可能不应答。 */
void O2Sensor::forceQuery() {
    sendQuery(0u, 10u);
}

/**
 * @brief 发送"切回被动查询(标准 Modbus)"命令（规格书 2.5 节）
 * @remark FF 01 01 8B 00 52 00 00 00 00 21；只改通信模式，不改量程/标定
 */
void O2Sensor::sendPassiveModeCmd() {
    static const uint8_t f[11] = {
        0xFFu, 0x01u, 0x01u, 0x8Bu, 0x00u, 0x52u,
        0x00u, 0x00u, 0x00u, 0x00u, 0x21u
    };
    Serial1.write(f, sizeof(f));
    Serial1.flush();
}

/**
 * @brief 非阻塞周期驱动
 * @param now 当前毫秒
 */
void O2Sensor::update(uint32_t now) {
    /* ---- 1. 主动查询调度 ---- */
    if (O2_QUERY_ACTIVE) {
        if (!_awaiting && (uint32_t)(now - _next_query_at) >= O2_QUERY_PERIOD_MS) {
            forceQuery();
        }
        if (_awaiting && (uint32_t)(now - _query_sent_at) >= QUERY_TIMEOUT_MS) {
            _awaiting = false;                 /* 超时丢弃本次，不扣在线 */
            _next_query_at = now;
        }
    }

    /* ---- 2. 接收字节流 → Modbus 状态机 ---- */
    while (Serial1.available()) {
        _rxBytes++;
        feedByte((uint8_t)Serial1.read());
    }

    /* ---- 3. 输出模式兜底：从未收到有效帧 → 尝试切回标准 Modbus ---- */
#if O2_MODE_RECOVER_EN
    if (_frameCount == 0u && _recover_count < O2_MODE_RECOVER_MAX &&
        (uint32_t)(now - _boot_at) >= O2_MODE_RECOVER_MS &&
        (uint32_t)(now - _last_recover_at) >= O2_MODE_RECOVER_MS) {
        sendPassiveModeCmd();
        _last_recover_at = now;
        _recover_count++;
    }
#endif

    /* ---- 4. 在线判定 ---- */
    _online = (_last_valid_at != 0u) && ((uint32_t)(now - _last_valid_at) < O2_OFFLINE_MS);
}

/** @brief 记录一个被丢弃的原始字节（8字节环形缓存，调试输出用） */
void O2Sensor::pushNoise(uint8_t b) {
    for (uint8_t i = 0; i < 7u; i++) _noise[i] = _noise[i + 1];
    _noise[7] = b;
    _noiseN = 8;
}

/** @brief 记录一整帧被丢弃的字节 */
void O2Sensor::pushNoiseFrame(const uint8_t *buf, uint8_t n) {
    for (uint8_t i = 0; i < n; i++) pushNoise(buf[i]);
}

/**
 * @brief Modbus-RTU 接收状态机
 * @remark 帧结构: [任意地址][03][字节数N][N字节数据][CRC低][CRC高]
 *         同步只依赖"功能码0x03 + 合法字节数 + 合法CRC16"，
 *         不锁死从站地址，避免地址不匹配导致完全收不到数据。
 */
void O2Sensor::feedByte(uint8_t b) {
    if (_rxn == 0) {                          /* 任意字节先作为候选地址 */
        _rxb[0] = b;
        _rxn = 1;
        return;
    }
    if (_rxn == 1) {                          /* 功能码必须为 0x03 */
        if (b == 0x03u) {
            _rxb[1] = b;
            _rxn = 2;
        } else {
            pushNoise(b);
            _errCount++;
            _rxb[0] = b;                      /* 当前字节作为新的候选地址 */
            _rxn = 1;
        }
        return;
    }
    if (_rxn == 2) {                          /* 数据字节数 N */
        if (b >= 2u && b <= (uint8_t)(RX_CAP - 5u)) {
            _rxb[2] = b;
            _expect = (uint8_t)(3u + b + 2u);
            _rxn = 3;
        } else {
            pushNoise(b);
            _errCount++;
            _rxb[0] = b;
            _rxn = 1;
        }
        return;
    }
    _rxb[_rxn++] = b;
    if (_rxn < _expect) return;

    /* ---- 整帧收满 → CRC16 校验 ---- */
    uint8_t n = _expect;
    uint16_t crc = modbusCrc16(_rxb, (uint8_t)(n - 2u));
    uint16_t rx  = (uint16_t)_rxb[n - 2] | ((uint16_t)_rxb[n - 1] << 8);
    if (crc == rx && _rxb[2] >= 4u) {
        _frameCount++;
        _raw_len = n;
        memcpy(_last_raw, _rxb, n);
        _new_frame = true;
        parseFrame(n);
#if (SENSOR_BAUD_AUTO && defined(ARDUINO_ARCH_ESP32))
        /* 模式兜底(0x8B)/回落路径下首次收到有效帧 → 落盘波特率，
         * 避免下次上电重复 7 档探测（探测命中路径已在 begin() 置位跳过） */
        if (!_baud_saved) {
            nvsSaveBaud("o2baud", _baud);
            _baud_saved = true;
        }
#endif
        _last_valid_at = millis();
        _last_resp_ms = (_awaiting) ? (uint16_t)(millis() - _query_sent_at) : 0;
        _awaiting = false;
        _next_query_at = millis();
    } else {
        _errCount++;
        pushNoiseFrame(_rxb, n);               /* 校验失败帧进噪声缓存供诊断 */
    }
    _rxn = 0;
}

/**
 * @brief 单帧字段解析（4MZ-HH Modbus 寄存器映射）
 * @param n 整帧长度
 * @remark 应答: [0]=地址 [1]=03 [2]=字节数 [3..4]=寄存器0 [5..6]=寄存器1 ...
 *         寄存器0: bit15-12=单位(0100=%VOL) bit11-8=小数位数
 *         寄存器1: 当前浓度（×10^小数位）
 */
void O2Sensor::parseFrame(uint8_t n) {
    if (n < 9u) return;                       /* 至少要有寄存器0/1共4字节数据 */
    uint16_t reg0 = ((uint16_t)_rxb[3] << 8) | _rxb[4];
    uint16_t conc = ((uint16_t)_rxb[5] << 8) | _rxb[6];
    uint8_t  dp   = (uint8_t)((reg0 >> 8) & 0x0Fu);   /* 小数位编码 */
    float scale = 1.0f;
    switch (dp) {
        case 0x4u:  scale = 10.0f;  break;    /* 一位小数 */
        case 0x8u:  scale = 100.0f; break;    /* 两位小数 */
        case 0xCu:  scale = 1000.0f; break;   /* 三位小数 */
        default:    scale = 1.0f;   break;    /* 0x0: 无小数位 */
    }
    _unit  = (uint8_t)((reg0 >> 12) & 0x0Fu);         /* 单位编码: 0=ppm 4=%VOL 6=mg/m3 8=ppb */
    _dec   = dp;
    /* 读满 10 寄存器时顺带取状态字/量程/气体类型，用于诊断与合理性判断 */
    if (n >= 17u) _status  = ((uint16_t)_rxb[13] << 8) | _rxb[14];  /* 寄存器5 */
    if (n >= 15u) _range   = ((uint16_t)_rxb[11] << 8) | _rxb[12];  /* 寄存器4 */
    if (n >= 23u) _gastype = _rxb[19];                /* 寄存器8 高字节=气体类型(67=O2) */
    pushValid((float)conc / scale);
}

/**
 * @brief 范围过滤 + 滑动中值滤波(窗口5)
 * @param raw 校验通过的原始浓度
 * @remark 越界即丢弃（不进入滤波器、不更新显示/报警）
 */
void O2Sensor::pushValid(float raw) {
    if (raw < O2_RANGE_MIN || raw > O2_RANGE_MAX) return;   /* 范围过滤 */
    if (_histN < MEDIAN_WINDOW) {
        _hist[_histN++] = raw;
    } else {
        for (uint8_t i = 0; i < MEDIAN_WINDOW - 1; i++) _hist[i] = _hist[i + 1];
        _hist[MEDIAN_WINDOW - 1] = raw;
    }
    if (_histN >= 3) {                                     /* 滑动中值 */
        float tmp[MEDIAN_WINDOW];
        memcpy(tmp, _hist, _histN * sizeof(tmp[0]));       /* 只拷贝已填充的有效样本 */
        for (uint8_t i = 0; i < _histN - 1; i++) {         /* 冒泡(小窗足够)，未填满窗不参与 */
            for (uint8_t j = 0; j < _histN - 1 - i; j++) {
                if (tmp[j] > tmp[j + 1]) { float t = tmp[j]; tmp[j] = tmp[j + 1]; tmp[j + 1] = t; }
            }
        }
        _value = tmp[_histN / 2];                          /* 有效样本的中位数(奇数个精确) */
    } else {
        _value = raw;
    }
}

/**
 * @brief 传感器自身休眠指令（若 O2_USE_SENSOR_SLEEP=1，付之实现；
 *        4MZ-HH 规格书未见休眠命令，默认关闭）
 */
void O2Sensor::sendSleepCmd() {
#if O2_USE_SENSOR_SLEEP
    /* 预留 */
#endif
}

/**
 * @brief 传感器唤醒指令
 */
void O2Sensor::sendWakeCmd() {
#if O2_USE_SENSOR_SLEEP
    /* 预留 */
#endif
}
