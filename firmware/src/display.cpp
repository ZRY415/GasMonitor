/**
 * @file display.cpp
 * @brief OLED SSD1306 驱动与界面实现。
 */
#include "display.h"
#include <Wire.h>
#include <string.h>

/* ---- 显示总线选择 ----
 * OLED_BUS_SEL=0 → 板载屏走 Wire (IO17/18)
 * OLED_BUS_SEL=1 → 外接屏走 Wire1 (IO40/41)，与板载屏/ IP5306 的总线完全隔离
 * ESP32-S3 具备两路 I2C 控制器，两路可同时工作、互不影响。 */
#if defined(ARDUINO_ARCH_ESP32) && (OLED_BUS_SEL != 0u)
  #define OLED_WIRE   Wire1
  #define OLED_SDA    PIN_OLED_EXT_SDA
  #define OLED_SCL    PIN_OLED_EXT_SCL
#else
  #define OLED_WIRE   Wire
  #define OLED_SDA    PIN_OLED_SDA
  #define OLED_SCL    PIN_OLED_SCL
#endif

Display g_disp;   /*!< 全局实例 */

/* ==================================================================
 * 6x8 ASCII 字体（32~126），每字符6字节（水平位映射: 每行字节位0..5=列, 位略）
 *        实际按“列优先”5x7风格存储：每字节代表一列像素(LSB在顶部)
 *  注：本表为通用 font6x8 标准字形，字符显示位置按x逐列推进
 * ================================================================== */
static const uint8_t FONT6x8[95][6] = {
    {0x00,0x00,0x00,0x00,0x00,0x00}, /* 32 ' ' */
    {0x00,0x00,0x5F,0x00,0x00,0x00}, /* 33 '!' */
    {0x00,0x07,0x00,0x07,0x00,0x00}, /* 34 '"' */
    {0x14,0x7F,0x14,0x7F,0x14,0x00}, /* 35 '#' */
    {0x24,0x2A,0x7F,0x2A,0x12,0x00}, /* 36 '$' */
    {0x23,0x13,0x08,0x64,0x62,0x00}, /* 37 '%' */
    {0x36,0x49,0x55,0x22,0x50,0x00}, /* 38 '&' */
    {0x00,0x05,0x03,0x00,0x00,0x00}, /* 39 ''' */
    {0x00,0x1C,0x22,0x41,0x00,0x00}, /* 40 '(' */
    {0x00,0x41,0x22,0x1C,0x00,0x00}, /* 41 ')' */
    {0x08,0x2A,0x1C,0x2A,0x08,0x00}, /* 42 '*' */
    {0x08,0x08,0x3E,0x08,0x08,0x00}, /* 43 '+' */
    {0x00,0x50,0x30,0x00,0x00,0x00}, /* 44 ',' */
    {0x08,0x08,0x08,0x08,0x08,0x00}, /* 45 '-' */
    {0x00,0x60,0x60,0x00,0x00,0x00}, /* 46 '.' */
    {0x20,0x10,0x08,0x04,0x02,0x00}, /* 47 '/' */
    {0x3E,0x51,0x49,0x45,0x3E,0x00}, /* 48 '0' */
    {0x00,0x42,0x7F,0x40,0x00,0x00}, /* 49 '1' */
    {0x42,0x61,0x51,0x49,0x46,0x00}, /* 50 '2' */
    {0x21,0x41,0x45,0x4B,0x31,0x00}, /* 51 '3' */
    {0x18,0x14,0x12,0x7F,0x10,0x00}, /* 52 '4' */
    {0x27,0x45,0x45,0x45,0x39,0x00}, /* 53 '5' */
    {0x3C,0x4A,0x49,0x49,0x30,0x00}, /* 54 '6' */
    {0x01,0x71,0x09,0x05,0x03,0x00}, /* 55 '7' */
    {0x36,0x49,0x49,0x49,0x36,0x00}, /* 56 '8' */
    {0x06,0x49,0x49,0x29,0x1E,0x00}, /* 57 '9' */
    {0x00,0x36,0x36,0x00,0x00,0x00}, /* 58 ':' */
    {0x00,0x56,0x36,0x00,0x00,0x00}, /* 59 ';' */
    {0x00,0x08,0x14,0x22,0x41,0x00}, /* 60 '<' */
    {0x14,0x14,0x14,0x14,0x14,0x00}, /* 61 '=' */
    {0x41,0x22,0x14,0x08,0x00,0x00}, /* 62 '>' */
    {0x02,0x01,0x51,0x09,0x06,0x00}, /* 63 '?' */
    {0x32,0x49,0x79,0x41,0x3E,0x00}, /* 64 '@' */
    {0x7E,0x11,0x11,0x11,0x7E,0x00}, /* 65 'A' */
    {0x7F,0x49,0x49,0x49,0x36,0x00}, /* 66 'B' */
    {0x3E,0x41,0x41,0x41,0x22,0x00}, /* 67 'C' */
    {0x7F,0x41,0x41,0x22,0x1C,0x00}, /* 68 'D' */
    {0x7F,0x49,0x49,0x49,0x41,0x00}, /* 69 'E' */
    {0x7F,0x09,0x09,0x01,0x01,0x00}, /* 70 'F' */
    {0x3E,0x41,0x41,0x51,0x32,0x00}, /* 71 'G' */
    {0x7F,0x08,0x08,0x08,0x7F,0x00}, /* 72 'H' */
    {0x00,0x41,0x7F,0x41,0x00,0x00}, /* 73 'I' */
    {0x20,0x40,0x41,0x3F,0x01,0x00}, /* 74 'J' */
    {0x7F,0x08,0x14,0x22,0x41,0x00}, /* 75 'K' */
    {0x7F,0x40,0x40,0x40,0x40,0x00}, /* 76 'L' */
    {0x7F,0x02,0x04,0x02,0x7F,0x00}, /* 77 'M' */
    {0x7F,0x04,0x08,0x10,0x7F,0x00}, /* 78 'N' */
    {0x3E,0x41,0x41,0x41,0x3E,0x00}, /* 79 'O' */
    {0x7F,0x09,0x09,0x09,0x06,0x00}, /* 80 'P' */
    {0x3E,0x41,0x51,0x21,0x5E,0x00}, /* 81 'Q' */
    {0x7F,0x09,0x19,0x29,0x46,0x00}, /* 82 'R' */
    {0x46,0x49,0x49,0x49,0x31,0x00}, /* 83 'S' */
    {0x01,0x01,0x7F,0x01,0x01,0x00}, /* 84 'T' */
    {0x3F,0x40,0x40,0x40,0x3F,0x00}, /* 85 'U' */
    {0x1F,0x20,0x40,0x20,0x1F,0x00}, /* 86 'V' */
    {0x7F,0x20,0x18,0x20,0x7F,0x00}, /* 87 'W' */
    {0x63,0x14,0x08,0x14,0x63,0x00}, /* 88 'X' */
    {0x03,0x04,0x78,0x04,0x03,0x00}, /* 89 'Y' */
    {0x61,0x51,0x49,0x45,0x43,0x00}, /* 90 'Z' */
    {0x00,0x00,0x7F,0x41,0x41,0x00}, /* 91 '[' */
    {0x02,0x04,0x08,0x10,0x20,0x00}, /* 92 '\' */
    {0x41,0x41,0x41,0x7F,0x00,0x00}, /* 93 ']' */
    {0x04,0x02,0x01,0x02,0x04,0x00}, /* 94 '^' */
    {0x40,0x40,0x40,0x40,0x40,0x00}, /* 95 '_' */
    {0x00,0x01,0x02,0x04,0x00,0x00}, /* 96 '`' */
    {0x20,0x54,0x54,0x54,0x78,0x00}, /* 97 'a' */
    {0x7F,0x48,0x44,0x44,0x38,0x00}, /* 98 'b' */
    {0x38,0x44,0x44,0x44,0x20,0x00}, /* 99 'c' */
    {0x38,0x44,0x44,0x48,0x7F,0x00}, /* 100 'd' */
    {0x38,0x54,0x54,0x54,0x18,0x00}, /* 101 'e' */
    {0x08,0x7E,0x09,0x01,0x02,0x00}, /* 102 'f' */
    {0x0C,0x52,0x52,0x52,0x3E,0x00}, /* 103 'g' */
    {0x7F,0x08,0x04,0x04,0x78,0x00}, /* 104 'h' */
    {0x00,0x44,0x7D,0x40,0x00,0x00}, /* 105 'i' */
    {0x20,0x40,0x44,0x3D,0x00,0x00}, /* 106 'j' */
    {0x7F,0x10,0x28,0x44,0x00,0x00}, /* 107 'k' */
    {0x00,0x41,0x7F,0x40,0x00,0x00}, /* 108 'l' */
    {0x7C,0x04,0x18,0x04,0x78,0x00}, /* 109 'm' */
    {0x7C,0x08,0x04,0x04,0x78,0x00}, /* 110 'n' */
    {0x38,0x44,0x44,0x44,0x38,0x00}, /* 111 'o' */
    {0x7C,0x14,0x14,0x14,0x08,0x00}, /* 112 'p' */
    {0x08,0x14,0x14,0x18,0x7C,0x00}, /* 113 'q' */
    {0x7C,0x08,0x04,0x04,0x08,0x00}, /* 114 'r' */
    {0x48,0x54,0x54,0x54,0x20,0x00}, /* 115 's' */
    {0x04,0x3F,0x44,0x40,0x20,0x00}, /* 116 't' */
    {0x3C,0x40,0x40,0x20,0x7C,0x00}, /* 117 'u' */
    {0x1C,0x20,0x40,0x20,0x1C,0x00}, /* 118 'v' */
    {0x3C,0x40,0x30,0x40,0x3C,0x00}, /* 119 'w' */
    {0x44,0x28,0x10,0x28,0x44,0x00}, /* 120 'x' */
    {0x0C,0x50,0x50,0x50,0x3C,0x00}, /* 121 'y' */
    {0x44,0x64,0x54,0x4C,0x44,0x00}, /* 122 'z' */
    {0x00,0x08,0x36,0x41,0x00,0x00}, /* 123 '{' */
    {0x00,0x00,0x7F,0x00,0x00,0x00}, /* 124 '|' */
    {0x00,0x41,0x36,0x08,0x00,0x00}, /* 125 '}' */
    {0x08,0x08,0x2A,0x1C,0x08,0x00}, /* 126 '~' */
};

/* ==================================================================
 * 12x12 汉字字形（每字符12行×2字节，位11..0，MSB=左）。字形为简约示意体，
 * 如需更高质量字形可替换为该字符的 12x12 点阵数据。
 * ================================================================== */
typedef struct { const char   utf[4]; const uint16_t g[12]; } CJKGlyph;
static const CJKGlyph CJK_TABLE[] = {
    {"正", {0x0FF0,0x0080,0x0080,0x0080,0x0FF0,0x0080,
            0x0080,0x0080,0x0FC0,0x0040,0x0080,0x0000}},
    {"常", {0x1FF0,0x0080,0x1FF0,0x0080,0x0040,0x1FF0,
            0x0020,0x0020,0x0FFC,0x0000,0x0000,0x0000}},
    {"报", {0x0420,0x0420,0x7FF8,0x0420,0x0420,0x0420,
            0x0420,0x0424,0x0428,0x0430,0x0400,0x0000}},
    {"警", {0x1FF0,0x0080,0x1FF0,0x1084,0x1084,0x1FFC,
            0x0080,0x0080,0x0080,0x0E80,0x0F00,0x0000}},
    {"低", {0x0080,0x0090,0x0FF8,0x0090,0x0090,0x0FF0,
            0x0008,0x01F8,0x0008,0x0010,0x0020,0x0000}},
    {"电", {0x0000,0x0FF8,0x0400,0x0400,0x0FF8,0x0484,
            0x0484,0x0484,0x0FFE,0x0000,0x0000,0x0000}},
    {"量", {0x0FF4,0x0008,0x0FF0,0x0008,0x0FF8,0x0008,
            0x01F8,0x0288,0x1FF0,0x0000,0x0000,0x0000}},
    {"请", {0x0080,0x0090,0x1FFC,0x0000,0x1FF0,0x0210,
            0x0210,0x0210,0x07E0,0x0000,0x0000,0x0000}},
    {"充", {0x0F00,0x0080,0x0080,0x0080,0x1FF8,0x0988,
            0x0908,0x0008,0x0008,0x0010,0x00E0,0x0000}},
    {"再", {0x1FF0,0x0008,0x0008,0x1FF8,0x0108,0x0108,
            0x0108,0x1FF8,0x0004,0x0008,0x0000,0x0000}},
    {"见", {0x1FF0,0x0108,0x0108,0x0108,0x0108,0x0108,
            0x0108,0x1FFE,0x0000,0x0000,0x0000,0x0000}},
};
#define CJK_N  (sizeof(CJK_TABLE)/sizeof(CJK_TABLE[0]))

/* ==================================================================
 * SSD1306 底层
 * ================================================================== */
void Display::writeCmd(uint8_t c) {
    OLED_WIRE.beginTransmission(_addr);
    OLED_WIRE.write(0x00);         /* Co=0, D/C#=0 → 命令 */
    OLED_WIRE.write(c);
    OLED_WIRE.endTransmission();
}

void Display::writeData(const uint8_t *d, uint16_t n) {
    while (n > 0) {
        uint16_t chunk = (n > 16) ? 16 : n;   /* Wire 缓冲分成小块 */
        OLED_WIRE.beginTransmission(_addr);
        OLED_WIRE.write(0x40);     /* D/C#=1 → 数据 */
        for (uint16_t i = 0; i < chunk; i++) OLED_WIRE.write(d[i]);
        OLED_WIRE.endTransmission();
        d += chunk; n -= chunk;
    }
}

/**
 * @brief 扫描本路 I2C 总线，收集有 ACK 的从机地址
 * @param found 结果数组
 * @param maxN 数组容量
 * @return 找到的从机数量
 */
uint8_t Display::scanBus(uint8_t *found, uint8_t maxN) {
    /* 总线悬空时 endTransmission() 会随机返回 ACK(幽灵地址), 每次扫描结果都不同。
     * 因此连扫 3 遍, 只保留 3 遍都稳定应答的地址, 真实从机才会通过。 */
    const uint8_t kPass = 3u;
    uint8_t hits[112];
    for (uint8_t i = 0; i < 112u; i++) hits[i] = 0u;
    for (uint8_t p = 0; p < kPass; p++) {
        for (uint8_t a = 0x08u; a < 0x78u; a++) {
            OLED_WIRE.beginTransmission(a);
            if (OLED_WIRE.endTransmission() == 0u) hits[a - 0x08u]++;
        }
    }
    uint8_t n = 0;
    for (uint8_t a = 0x08u; a < 0x78u; a++) {
        if (hits[a - 0x08u] >= kPass) {
            if (n < maxN) found[n++] = a;
        }
    }
    return n;
}

void Display::setPageAddr(uint8_t page) {
    writeCmd(0xB0 | (page & 0x07));   /* 页地址 */
#if (OLED_CTRL_SH1106)
    /* SH1106 显存 132 列, 可见区从第 2 列开始, 必须加偏移否则画面整体左移2列 */
    writeCmd(0x00 | (2 & 0x0F));      /* 列低位=2 */
    writeCmd(0x10 | ((2 >> 4) & 0x0F));/* 列高位 */
#else
    writeCmd(0x00 | (0x00 & 0x0F));   /* 列低位=0 */
    writeCmd(0x10 | ((0x00 >> 4) & 0x0F)); /* 列高位 */
#endif
}

bool Display::probeI2C() {
    OLED_WIRE.beginTransmission(_addr);
    return (OLED_WIRE.endTransmission() == 0u);
}

bool Display::begin() {
#if defined(ARDUINO_ARCH_ESP32)
    /* ESP32: begin(sda, scl) 直接指定本路 I2C 引脚 */
    OLED_WIRE.begin(OLED_SDA, OLED_SCL);
#else
    OLED_WIRE.setSCL(OLED_SCL);
    OLED_WIRE.setSDA(OLED_SDA);
    OLED_WIRE.begin();
#endif
    OLED_WIRE.setClock(400000);       /* 400kHz 提升刷新速度（数据更新→刷新≤100ms） */
    _addr = OLED_I2C_ADDR;            /* 默认地址，扫描后再修正 */

    /* 总线扫描：先确认屏在不在、地址是 0x3C 还是 0x3D */
    uint8_t found[8];
    uint8_t nFound = scanBus(found, 8u);
#if defined(ARDUINO_ARCH_ESP32)
    if (nFound == 0u) {
        Serial.printf("[I2C] SDA=%d SCL=%d 上未发现任何从机(检查供电/接线)\r\n",
                      (int)OLED_SDA, (int)OLED_SCL);
    } else {
        Serial.printf("[I2C] SDA=%d SCL=%d 发现 %u 个从机:", (int)OLED_SDA, (int)OLED_SCL, nFound);
        for (uint8_t i = 0; i < nFound; i++) Serial.printf(" 0x%02X", found[i]);
        Serial.printf("\r\n");
    }
#endif
    if (nFound == 0u) { _on = false; return false; }

    /* 地址选择：优先 0x3C，其次 0x3D，最后取扫描到的第一个 */
    _addr = OLED_I2C_ADDR;
    bool addrOk = false;
    for (uint8_t i = 0; i < nFound; i++) if (found[i] == OLED_I2C_ADDR) addrOk = true;
    if (!addrOk) {
        bool alt = false;
        for (uint8_t i = 0; i < nFound; i++) if (found[i] == 0x3Du) alt = true;
        _addr = alt ? 0x3Du : found[0];
#if defined(ARDUINO_ARCH_ESP32)
        Serial.printf("[I2C] 0x%02X 无应答, 改用 0x%02X\r\n", (unsigned)OLED_I2C_ADDR, (unsigned)_addr);
#endif
    }

    /* 总线先探测：无 ACK 说明屏幕未上总线，初始化无意义 */
    if (!probeI2C()) { _on = false; return false; }

    /* 控制器初始化：SH1106 与 SSD1306 命令集不同，按宏选择 */
#if (OLED_CTRL_SH1106)
    writeCmd(0xAE);                   /* 显示关闭 */
    writeCmd(0xD5); writeCmd(0x80);   /* 时钟分频 */
    writeCmd(0xA8); writeCmd(0x3F);   /* 复用比 63 */
    writeCmd(0xD3); writeCmd(0x00);   /* 显示偏移 */
    writeCmd(0x40);                   /* 起始行0 */
    writeCmd(0xAD); writeCmd(0x8B);   /* SH1106: 电荷泵/DC-DC 开启(必须, 否则不亮) */
    writeCmd(0xA4);                   /* 显示RAM内容 */
    writeCmd(0xA6);                   /* 正常显示(非反白) */
#else
    writeCmd(0xAE);                   /* 显示关闭 */
    writeCmd(0xD5); writeCmd(0x80);   /* 时钟分频 */
    writeCmd(0xA8); writeCmd(0x3F);   /* 复用比 63 */
    writeCmd(0xD3); writeCmd(0x00);   /* 显示偏移 */
    writeCmd(0x40);                   /* 起始行0 */
    writeCmd(0x8D); writeCmd(0x14);   /* 电荷泵开启 */
    writeCmd(0x20); writeCmd(0x00);   /* 水平寻址(仅SSD1306) */
    writeCmd(0xA4);                   /* 显示RAM内容 */
    writeCmd(0xA6);                   /* 正常显示(非反白) */
#endif
#if (OLED_FLIP_180)
    writeCmd(0xA1);                   /* 段方向: 左右镜像 */
    writeCmd(0xC8);                   /* COM扫描方向: 上下镜像 */
#else
    writeCmd(0xA0);                   /* 段方向: 正常 */
    writeCmd(0xC0);                   /* COM扫描方向: 正常 */
#endif
    writeCmd(0xDA); writeCmd(0x12);   /* COM引脚硬件配置 */
    writeCmd(0x81); writeCmd(0xCF);   /* 对比度 */
    writeCmd(0xD9); writeCmd(0xF1);   /* 预充电周期 */
    writeCmd(0xDB); writeCmd(0x40);   /* VCOMH */
    writeCmd(0xAF);                   /* 显示开启 */

    memset(_fb, 0, sizeof(_fb));
    memset(_sent, 0xFF, sizeof(_sent)); /* 初始全部标记为未发送 */
    _on = true;
    _page = DISP_PAGE_MAIN;
    _dirty = true;
    _o2 = 0; _co2 = 0; _alarm = false; _batt = 0; _charging = false;
    _o2_online = _co2_online = false; _press = 0.0f; _low = _critical = false;
    _low_blink_at = 0;
    update(millis());
    return true;
}

/**
 * @brief 立即清屏并下发
 */
void Display::clearAll() {
    clearFB();
    pushPages(0, OLED_PAGES - 1);
}

/**
 * @brief 立即下发帧缓冲中的有变化页（供直接作图后使用）
 */
void Display::flush() {
    pushPages(0, OLED_PAGES - 1);
}

void Display::on(bool enable) {
    if (enable && !_on) { _on = true; _dirty = true; writeCmd(0xAF); }
    if (!enable && _on)  { _on = false; writeCmd(0xAE); }
    _on = enable;
}

/* ---- 数据标脏 ---- */
void Display::setO2(float v, bool online) { _o2 = v; _o2_online = online; _dirty = true; }
void Display::setCO2(float v, bool online){ _co2 = v; _co2_online = online; _dirty = true; }
void Display::setStatus(bool alarm)        { _alarm = alarm; _dirty = true; }
void Display::setBattery(int p, bool chg, bool low, bool crit) {
    _batt = p; _charging = chg; _low = low; _critical = crit; _dirty = true;
}
void Display::setPressure(float mpa) { _press = mpa; _dirty = true; }
void Display::setPage(uint8_t p) {
    if (p <= DISP_PAGE_PRESSURE) { _page = p; _dirty = true; }
}

/* ---- 帧缓冲原语 ---- */
inline void Display::px(uint8_t x, uint8_t y, bool on_) {
    if (x >= OLED_W || y >= OLED_H) return;
    uint8_t &b = _fb[(y >> 3) * OLED_W + x];      /* 页内位: 低→高 */
    if (on_) b |= (uint8_t)(1u << (y & 7u));
    else     b &= (uint8_t)~(1u << (y & 7u));
}

void Display::fillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, bool on_) {
    for (uint8_t j = 0; j < h; j++)
        for (uint8_t i = 0; i < w; i++)
            px((uint8_t)(x + i), (uint8_t)(y + j), on_);
}

void Display::fillCircle(uint8_t xc, uint8_t yc, uint8_t r, bool on_) {
    for (int dy = -(int)r; dy <= (int)r; dy++)
        for (int dx = -(int)r; dx <= (int)r; dx++)
            if ((int)(dx * dx + dy * dy) <= (int)r * (int)r)
                px((uint8_t)(xc + dx), (uint8_t)(yc + dy), on_);
}

void Display::drawHLine(uint8_t x, uint8_t y, uint8_t w, bool on_) {
    for (uint8_t i = 0; i < w; i++) px((uint8_t)(x + i), y, on_);
}
void Display::drawVLine(uint8_t x, uint8_t y, uint8_t h, bool on_) {
    for (uint8_t j = 0; j < h; j++) px(x, (uint8_t)(y + j), on_);
}

void Display::drawChar6x8(uint8_t x, uint8_t y, char c, bool on_) {
    if (c < 0x20 || c > 0x7E) return;
    const uint8_t *g = FONT6x8[c - 0x20];
    for (uint8_t col = 0; col < 6; col++) {
        uint8_t line = g[col];
        for (uint8_t r = 0; r < 8; r++)
            if (line & (1u << r)) px((uint8_t)(x + col), (uint8_t)(y + r), on_);
    }
}

void Display::drawStr6x8(uint8_t x, uint8_t y, const char *s, bool on_) {
    while (*s) {
        drawChar6x8(x, y, *s++, on_);
        x += 6;
    }
}

void Display::drawCharBig(uint8_t x, uint8_t y, char c, bool on_) {
    if (c < 0x20 || c > 0x7E) return;
    const uint8_t *g = FONT6x8[c - 0x20];
    for (uint8_t col = 0; col < 6; col++) {      /* 每个源像素 → 2x2 块 */
        uint8_t line = g[col];
        for (uint8_t r = 0; r < 8; r++)
            if (line & (1u << r)) {
                fillRect((uint8_t)(x + col * 2), (uint8_t)(y + r * 2), 2, 2, on_);
            }
    }
}

void Display::drawStrBig(uint8_t x, uint8_t y, const char *s, bool on_) {
    while (*s) {
        drawCharBig(x, y, *s++, on_);
        x += 12;                                 /* 12x16 字宽 */
    }
}

void Display::drawCJK12(uint8_t x, uint8_t y, const uint16_t *g, bool on_) {
    for (uint8_t r = 0; r < 12; r++) {
        uint16_t row = g[r];
        for (uint8_t c = 0; c < 12; c++)
            px((uint8_t)(x + c), (uint8_t)(y + r),
               (row & (0x800u >> c)) ? on_ : !on_);
    }
}

/**
 * @brief 按 UTF-8 字符串绘制（ASCII 与汉字混合）
 * @param x,y 左上角
 * @param s UTF-8 字符串（汉字按3字节识别，查表绘制12x12）
 * @param on_ 点亮=前景
 * @return 无 */
void Display::drawCJKString(uint8_t x, uint8_t y, const char *s, bool on_) {
    const uint8_t *p = (const uint8_t *)s;
    uint8_t xpos = x;
    while (*p) {
        if (*p < 0x80u) {                       /* ASCII */
            drawChar6x8(xpos, y, (char)*p++, on_);
            xpos += 6;
        } else {                                /* 汉字(3字节) */
            for (uint8_t i = 0; i < CJK_N; i++) {
                if ((uint8_t)CJK_TABLE[i].utf[0] == p[0] &&
                    (uint8_t)CJK_TABLE[i].utf[1] == p[1] &&
                    (uint8_t)CJK_TABLE[i].utf[2] == p[2]) {
                    drawCJK12(xpos, y, CJK_TABLE[i].g, on_);
                    break;
                }
            }
            p += 3;
            xpos += 12;
        }
    }
}

/**
 * @brief 清空帧缓冲 */
void Display::clearFB() { memset(_fb, 0, sizeof(_fb)); }

/**
 * @brief 将指定页区间内"有变化"的页下发到 SSD1306（局部刷新）
 * @param from 起始页(0..7)
 * @param to   结束页(含)
 * @return 无 */
void Display::pushPages(uint8_t from, uint8_t to) {
    for (uint8_t pg = from; pg <= to; pg++) {
        const uint8_t *row = &_fb[pg * OLED_W];
        const uint8_t *old = &_sent[pg * OLED_W];
        bool same = true;
        for (uint8_t i = 0; i < OLED_W; i++) {
            if (row[i] != old[i]) { same = false; break; }
        }
        if (same) continue;                       /* 本页无变化：不重绘，防闪烁 */
        setPageAddr(pg);
        writeData(row, OLED_W);
        memcpy(&_sent[pg * OLED_W], row, OLED_W); /* 更新快照 */
    }
}

/**
 * @brief 绘制电池图标（右上角） */
void Display::renderBatteryIcon() {
    /* 电池外框: x=120..127, y=1..6 */
    drawHLine(120, 1, 7, true);
    drawHLine(120, 6, 7, true);
    drawVLine(120, 1, 6, true);
    drawVLine(126, 1, 6, true);
    uint8_t nub = 127;
    px(nub, 3, true);
    px(nub, 4, true);

    uint8_t segs = 0;
    if (_critical) segs = 1;
    else if (_batt >= 75) segs = 4;
    else if (_batt >= 50) segs = 3;
    else if (_batt >= 25) segs = 2;
    else if (_batt >= 10) segs = 1;
    else segs = 1;

    bool blinkOn = !_critical || ((millis() / 400) % 2 == 0);   /* 低电闪烁 */
    if (blinkOn) {
        for (uint8_t s = 0; s < segs; s++) {
            fillRect((uint8_t)(121 + s), 2, 1, 4, true);        /* 每格1px */
        }
    }

    if (_charging) {                               /* 充电：电池前插头符号(3x5) */
        fillRect(122, 4, 4, 1, true);
        fillRect(124, 3, 1, 3, true);
    }
}

/* ==================================================================
 * 页面渲染
 * ================================================================== */

/**
 * @brief 主页面：O2(大号) / CO2 / 状态(报警反白) / 传感器在线指示 / 底部状态 */
void Display::renderMain() {
    char buf[24];
    /* 第1行: O2 大字号 + 单位 */
    drawStr6x8(0, 2, "O2", true);
    fmt_float(buf, _o2, 1);
    drawStrBig(20, 0, buf, true);                  /* 12x16 大字 */
    drawStr6x8(68, 4, "%VOL", true);

    /* 第2行: CO2 */
    drawStr6x8(0, 18, "CO2:", true);
    fmt_float(buf, _co2, 0);
    drawStr6x8(28, 18, buf, true);
    drawStr6x8(54, 18, "mg/m3", true);

    /* 第3行: 状态 正常/报警!  (报警时反白矩形) */
    if (_alarm) {
        fillRect(0, 26, 128, 12, true);            /* 反白底 */
        drawCJKString(4, 28, "报警", false);       /* 黑字 */
        drawChar6x8(34, 28, '!', false);
    } else {
        drawCJKString(4, 28, "正常", true);
    }

    /* 第4行: 传感器连接 ●在线 / +离线 */
    drawStr6x8(0, 42, "O2", true);
    if (_o2_online) fillCircle(24, 46, 2, true);
    else { drawHLine(22, 46, 6, true); drawVLine(25, 43, 6, true); }  /* '+'=离线 */
    drawStr6x8(30, 42, "CO2", true);
    if (_co2_online) fillCircle(54, 46, 2, true);
    else { drawHLine(52, 46, 6, true); drawVLine(55, 43, 6, true); }

    /* 第5行: 底部状态（压力小字 / 充电 / 低电量提示） */
    if (_charging) {
        drawStr6x8(0, 55, "CHG", true);
    } else if (_low) {
        bool bOn = !_critical || ((millis() / 400) % 2 == 0);
        if (bOn) drawCJKString(0, 55, "低电量请充电", true);
    }
}

/**
 * @brief 压力页：实时压力 + 单位换算(MPa / kg/cm²) + 报警提示 */
void Display::renderPressure() {
    char buf[24];
    drawStr6x8(0, 0, "==PRESSURE==", true);

    drawStr6x8(0, 12, "P:", true);
    fmt_float(buf, _press, 3);
    drawStr6x8(16, 12, buf, true);
    drawStr6x8(56, 12, "MPa", true);

    float kg = _press * 10.197f;                   /* 1MPa≈10.197kg/cm² */
    drawStr6x8(0, 22, "kg/cm2:", true);
    fmt_float(buf, kg, 2);
    drawStr6x8(48, 22, buf, true);

    if (_alarm) {
        fillRect(0, 34, 128, 12, true);
        drawCJKString(4, 36, "报警", false);
        drawChar6x8(34, 36, '!', false);
    } else {
        drawCJKString(4, 36, "正常", true);
    }
}

/**
 * @brief 周期渲染入口：重绘当前页到帧缓冲 → 下发脏页
 * @param now 当前毫秒 */
void Display::update(uint32_t now) {
    (void)now;
    if (!_dirty || !_on) { return; }
    _dirty = false;
    clearFB();
    if (_page == DISP_PAGE_PRESSURE) renderPressure();
    else                             renderMain();
    renderBatteryIcon();
    pushPages(0, OLED_PAGES - 1);
}