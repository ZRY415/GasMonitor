/**
 * @file display.h
 * @brief OLED 显示模块：0.96寸 SSD1306 (128x64, I2C 0x3C, PB6/PB7)。
 *        局部刷新（仅脏页下发，避免整屏闪烁）；中英文字体；电池格/充电图标/压力页。
 */
#ifndef __DISPLAY_H__
#define __DISPLAY_H__

#include <Arduino.h>
#include "config.h"

#define OLED_I2C_ADDR       0x3Cu   /*!< SSD1306 I2C 地址(7bit) */
#define OLED_W              128u
#define OLED_H              64u
#define OLED_PAGES          8u      /*!< 64/8 */

/* 页面定义 */
#define DISP_PAGE_MAIN      0u      /*!< 主页面：O2/CO2/状态/传感器标志 */
#define DISP_PAGE_PRESSURE  1u      /*!< 压力页：MPX5700AP 压力 + 单位换算 */

class Display {
public:
    /** @brief 初始化：I2C、SSD1306初始化序列、清屏  @return 初始化是否成功 */
    bool begin();
    /** @brief 探测 address 是否 ACK（总线健康检查，可反复调用） */
    bool probeI2C();
    /** @brief 立即清屏（全帧清空并下发） */
    void clearAll();
    /** @brief 立即下发帧缓冲中的变更页（无需标脏） */
    void flush();
    /** @brief 点亮/熄灭屏幕 */
    void on(bool enable);
    /** @brief 是否开启显示 */
    bool enabled() const { return _on; }

    /* ---- 数据下发（标脏，渲染在 update 中执行） ---- */
    void setO2(float v, bool online);        /*!< 更新O2值与在线标志 */
    void setCO2(float v, bool online);       /*!< 更新CO2值与在线标志 */
    void setStatus(bool alarm);              /*!< 系统状态：false=正常 true=报警 */
    void setBattery(int percent, bool charging, bool low, bool critical);
    void setPressure(float mpa);
    void setPage(uint8_t p);                 /*!< 0=主页面 1=压力页 */
    uint8_t page() const { return _page; }
    void drawCJKString(uint8_t x, uint8_t y, const char *s, bool on); /* UTF-8混合字符串 */

    /**
     * @brief 周期渲染：比较帧缓冲与上次发送，仅推送变化页（局部刷新）
     * @param now 当前毫秒
     * @return 无 */
    void update(uint32_t now);

private:
    uint8_t _fb[OLED_W * OLED_PAGES];        /*!< 帧缓冲 1KB（静态分配） */
    uint8_t _sent[OLED_W * OLED_PAGES];      /*!< 已发送快照，用于脏页差 */
    bool    _on;
    uint8_t _page;
    bool    _dirty;
    uint8_t _addr;                           /*!< 实际使用的 I2C 地址(0x3C/0x3D) */

    float   _o2; bool _o2_online;
    float   _co2; bool _co2_online;
    bool    _alarm;
    int     _batt; bool _charging; bool _low; bool _critical;
    float   _press;
    uint32_t _low_blink_at;

    /* SSD1306 底层操作 */
    void writeCmd(uint8_t c);
    void writeData(const uint8_t *d, uint16_t n);
    void setPageAddr(uint8_t page);
    uint8_t scanBus(uint8_t *found, uint8_t maxN);   /* 扫描总线上的从机地址 */
    void clearFB();
    void pushPages(uint8_t from, uint8_t to);   /* 已变更页下发 */

    /* 绘图原语（均在FB上操作） */
    void px(uint8_t x, uint8_t y, bool on);
    void fillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, bool on);
    void fillCircle(uint8_t x, uint8_t y, uint8_t r, bool on);
    void drawHLine(uint8_t x, uint8_t y, uint8_t w, bool on);
    void drawVLine(uint8_t x, uint8_t y, uint8_t h, bool on);
    void drawChar6x8(uint8_t x, uint8_t y, char c, bool on);
    void drawStr6x8(uint8_t x, uint8_t y, const char *s, bool on);
    void drawCharBig(uint8_t x, uint8_t y, char c, bool on);  /* 6x8放大2倍=12x16 */
    void drawStrBig(uint8_t x, uint8_t y, const char *s, bool on);
    void drawCJK12(uint8_t x, uint8_t y, const uint16_t *g, bool on); /* 12x12汉字 */
    /* 各区域绘制 */
    void renderMain();
    void renderPressure();
    void renderBatteryIcon();
};

extern Display g_disp;   /*!< 全局单例 */

#endif /* __DISPLAY_H__ */