/**
 * @file power_monitor.cpp
 * @brief 电源监测 + 低功耗 + 掉电配置存储 实现。
 *   分支一 (ESP32-S3, LILYGO T3-S3):
 *     - 深睡(deep sleep)替代 STM32 STOP: sleepFor() 不再返回, 唤醒=复位重启,
 *       运行模式经 RTC 内存(main.cpp)保留; 唤醒源=定时器+按键(IO9 ext0)
 *     - NVS(Preferences) 替代 Flash 末页存配置
 *     - esp_task_wdt 替代 IWDG
 *     - 电池: IO1 板载分压ADC(1S锂电) + IP5306(I2C 0x75) 充电状态
 *     - 上电写 IP5306 SYS_CTL0 bit1=1 禁用"轻负载~32s自动关机",
 *       否则深睡约32s后整板被电源芯片断电(移植关键!)
 *   分支二 (STM32F103): RTC闹钟+STOP, IWDG, Flash末页模拟EEPROM(原实现保留)
 */
#include "power_monitor.h"

#if defined(ARDUINO_ARCH_ESP32)
/* ==================================================================
 * ESP32-S3 (T3-S3) 实现
 * ================================================================== */
#include <Wire.h>
#include <Preferences.h>
#include <esp_sleep.h>
#include <esp_task_wdt.h>
#include <driver/rtc_io.h>

PowerMonitor g_power;   /*!< 全局实例 */

/* ---- 全局运行时配置（默认值来自config.h宏，运行时由NVS覆盖） ---- */
SystemCfg g_cfg = {
    CONFIG_MAGIC, 1u,
    O2_ALARM_MIN, O2_ALARM_MAX, O2_RELEASE_MIN, O2_RELEASE_MAX,
    CO2_ALARM_MAX, CO2_RELEASE_MAX,
    PRESS_ALARM_LOW, PRESS_ALARM_HIGH,
    0u, 0u
};

/* 电池电压-电量查表（1S 锂电, 满电4.2V; 空载OCV近似的非线性间插） */
static const BattTblEntry BAT_TBL[] = {
    {4.20f, 100}, {4.10f, 92}, {4.00f, 80}, {3.92f, 65}, {3.87f, 50},
    {3.82f, 35},  {3.78f, 22}, {3.74f, 12}, {3.70f, 5},  {3.60f, 0}
};
#define BAT_TBL_N (sizeof(BAT_TBL)/sizeof(BAT_TBL[0]))

volatile bool g_wake_int = false;      /*!< 任意中断唤醒（软关机退出判定, 兼容STM32接口） */

/* ---- IP5306 (I2C 0x75) 寄存器访问 ----
 * SYS_CTL0(0x00) bit1=1 → boost输出常开, 禁用轻负载自动关机(关键!)
 * CHG状态(0x70) bit3: 1=充电中; 0x71 bit3: 1=充满(未用) */
static bool s_ip5306_ok = false;

static uint8_t ip5306Read(uint8_t reg) {
    Wire.beginTransmission(IP5306_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0xFF;
    if (Wire.requestFrom((uint8_t)IP5306_I2C_ADDR, (uint8_t)1) != 1) return 0xFF;
    return Wire.read();
}
static bool ip5306Write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(IP5306_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission() == 0);
}

/**
 * @brief 初始化：GPIO、ADC、I2C/IP5306、加载NVS配置 */
void PowerMonitor::begin() {
    pinMode(PIN_SENSOR_PWR, OUTPUT);
    sensorPowerOn();                                   /* 默认持续供电 */

    pinMode(PIN_ADC_BATTERY, INPUT);
    pinMode(PIN_ADC_PRESSURE, INPUT);
    analogSetPinAttenuation(PIN_ADC_BATTERY, ADC_11db);   /* 电池节点≤2.1V */
    analogSetPinAttenuation(PIN_ADC_PRESSURE, ADC_11db);  /* 压力节点≤2.0V */

    /* I2C 总线（与 OLED 共用; display.begin 再调 Wire.begin 无害） */
    Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);

    /* IP5306: 禁用轻负载自动关机。必须在上电时配置一次;
     * 深睡后芯片仍保持寄存器(芯片自身供电), 冷启动重新写入即可 */
    uint8_t ctl0 = ip5306Read(0x00);
    if (ctl0 != 0xFF) {
        s_ip5306_ok = true;
        if ((ctl0 & 0x02u) == 0u) ip5306Write(0x00, ctl0 | 0x02u);
    }

    _vdd_mv   = 3300;         /* ESP32 ADC 出厂校准, VDD 不再参与换算 */
    _batt_v   = 0.0f;
    _batt_pct = 0;
    _charging = false;
    _sim_batt_v = -1.0f;
    _next_sample_at = millis();

    loadConfig();
}

/** @brief 初始化任务看门狗 TWDT（约12s超时, 深睡期间不运行）
 * @remark Arduino-ESP32(3.x/IDF5) API: esp_task_wdt_init 传配置结构体;
 *         核心启动时可能已默认初始化 TWDT, 此时用 reconfigure */
void PowerMonitor::iwdgInit() {
    esp_task_wdt_config_t cfg = {
        .timeout_ms     = WDT_TIMEOUT_S * 1000u,
        .idle_core_mask = 0,      /* 不监视IDLE任务 */
        .trigger_panic  = true,   /* 超时panic复位 */
    };
    if (esp_task_wdt_init(&cfg) != ESP_OK) {
        esp_task_wdt_reconfigure(&cfg);
    }
    esp_task_wdt_add(NULL);       /* 监视当前任务(loopTask) */
}

/** @brief 主循环喂狗 */
void PowerMonitor::iwdgFeed() { esp_task_wdt_reset(); }

/**
 * @brief 电压→电量% 查表插值
 * @param v 电池电压(V)
 * @return 0~100 */
int PowerMonitor::voltsToPercent(float v) {
    if (v >= BAT_TBL[0].v) return 100;
    if (v <= BAT_TBL[BAT_TBL_N - 1].v) return 0;
    for (uint8_t i = 0; i < BAT_TBL_N - 1; i++) {
        if (v <= BAT_TBL[i].v && v >= BAT_TBL[i + 1].v) {
            float k = (v - BAT_TBL[i + 1].v) / (BAT_TBL[i].v - BAT_TBL[i + 1].v);
            int pct = (int)(BAT_TBL[i + 1].pct + k * (BAT_TBL[i].pct - BAT_TBL[i + 1].pct));
            if (pct < 0) pct = 0; if (pct > 100) pct = 100;
            return pct;
        }
    }
    return 0;
}

/**
 * @brief 周期采样（内部1s节拍）：电池电压、充电状态 */
void PowerMonitor::update(uint32_t now) {
    if ((int32_t)(now - _next_sample_at) < 0) return;
    _next_sample_at = now + 1000u;
    sample();
}

void PowerMonitor::sample() {
    if (_sim_batt_v > 0.0f) {                         /* 自检注入模式 */
        _batt_v = _sim_batt_v;
    } else {
        /* IO1 板载 100k/100k 分压; analogReadMilliVolts 已出厂校准(mV) */
        uint32_t mv = (uint32_t)analogReadMilliVolts((uint8_t)PIN_ADC_BATTERY);
        _batt_v = (float)mv * BAT_DIVIDER / 1000.0f;
    }
    _batt_pct = voltsToPercent(_batt_v);

    /* 充电状态: IP5306 0x70 bit3 (1=充电中); 芯片不在则报未充电 */
    if (s_ip5306_ok) {
        uint8_t st = ip5306Read(0x70);
        _charging = (st != 0xFFu) && ((st & 0x08u) != 0u);
    } else {
        _charging = false;
    }
}

/* ---- 传感器电源门控 ---- */
void PowerMonitor::sensorPowerOn() {
#if SENSOR_PWR_ACTIVE_HIGH
    digitalWrite(PIN_SENSOR_PWR, HIGH);
#else
    digitalWrite(PIN_SENSOR_PWR, LOW);
#endif
}
void PowerMonitor::sensorPowerOff() {
#if SENSOR_PWR_ACTIVE_HIGH
    digitalWrite(PIN_SENSOR_PWR, LOW);
#else
    digitalWrite(PIN_SENSOR_PWR, HIGH);
#endif
}

/**
 * @brief 进入深睡 ms 毫秒（定时器唤醒 + 按键(IO9低)ext0唤醒）
 * @param ms 睡眠时长
 * @remark 不再返回: 唤醒即复位重启, setup()/loop() 从头执行;
 *         运行模式由 main.cpp 的 RTC 内存变量保留 */
void PowerMonitor::sleepFor(uint32_t ms) {
    sensorPowerOff();
    delay(10);
    DBG_SERIAL.flush();                               /* 让最后日志经USB CDC发出 */
    esp_sleep_enable_timer_wakeup((uint64_t)ms * 1000ULL);
    esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_BTN, 0);   /* 低电平=按下唤醒 */
    rtc_gpio_pullup_en((gpio_num_t)PIN_BTN);          /* 深睡期间保持内部上拉 */
    rtc_gpio_pulldown_dis((gpio_num_t)PIN_BTN);
    esp_deep_sleep_start();                           /* 不返回 */
    while (true) { }                                  /* 兜底(不可达) */
}

/**
 * @brief CRC32（简化多项式运算，非表驱动）
 * @param buf 数据指针
 * @param len 字节数
 * @return CRC32 */
uint32_t PowerMonitor::crc32(const uint8_t *buf, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
        }
    }
    return ~crc;
}

/**
 * @brief 从NVS加载配置（magic/CRC不符则保持默认值）
 * @return 无 */
void PowerMonitor::loadConfig() {
    Preferences p;
    if (!p.begin("gasm", true)) return;
    SystemCfg tmp;
    if (p.getBytesLength("cfg") == (size_t)sizeof(SystemCfg) &&
        p.getBytes("cfg", &tmp, sizeof(tmp))) {
        uint32_t crc = crc32((const uint8_t *)&tmp, sizeof(SystemCfg) - 4);
        if (tmp.magic == CONFIG_MAGIC && crc == tmp.crc32) {
            g_cfg = tmp;                              /* 有效: 覆盖默认值 */
        }
    }
    p.end();
}

/**
 * @brief 保存配置到NVS
 * @return 无 */
void PowerMonitor::saveConfig() {
    g_cfg.magic = CONFIG_MAGIC;
    g_cfg.version = 1u;
    g_cfg.crc32 = 0u;
    g_cfg.crc32 = crc32((const uint8_t *)&g_cfg, sizeof(SystemCfg) - 4);
    Preferences p;
    if (p.begin("gasm", false)) {
        p.putBytes("cfg", &g_cfg, sizeof(SystemCfg));
        p.end();
    }
}

/**
 * @brief 自检用：立即同步采样一次（不等待1s节拍） */
void PowerMonitor::sampleNow() { sample(); }

/** @brief RTC当前秒计数（ESP32 无独立RTC计数器, 以开机毫秒代替） */
uint32_t powerNowSeconds() { return millis() / 1000u; }

#else /* ================= STM32F103 原实现保留 ================= */
#include "stm32f1xx_hal_iwdg.h"
#include "stm32f1xx_hal.h"
#include <string.h>

PowerMonitor g_power;   /*!< 全局实例 */

/* ---- 全局运行时配置（默认值来自config.h宏，运行时由Flash覆盖） ---- */
SystemCfg g_cfg = {
    CONFIG_MAGIC, 1u,
    O2_ALARM_MIN, O2_ALARM_MAX, O2_RELEASE_MIN, O2_RELEASE_MAX,
    CO2_ALARM_MAX, CO2_RELEASE_MAX,
    PRESS_ALARM_LOW, PRESS_ALARM_HIGH,
    0u, 0u
};

/* 电池电压-电量查表（2串锂电非线性） */
static const BattTblEntry BAT_TBL[] = {
    {8.40f, 100}, {8.20f, 95}, {8.05f, 90}, {7.90f, 82}, {7.70f, 70},
    {7.50f, 58},  {7.30f, 46}, {7.10f, 36}, {6.90f, 27}, {6.70f, 19},
    {6.50f, 12},  {6.30f, 6},  {6.00f, 0}
};
#define BAT_TBL_N (sizeof(BAT_TBL)/sizeof(BAT_TBL[0]))

/* ---- 低功耗全局状态 ---- */
static IWDG_HandleTypeDef s_hiwdg;
volatile bool g_wake_int = false;      /*!< 任意中断唤醒（软关机退出判定） */
static volatile bool s_by_rtc = false;

/**
 * @brief RTC闹钟 ISR（C链接，供向量表调用）
 * @remark 清EXTI17与ALRF → 置唤醒标志 → 喂看门狗 */
extern "C" void RTC_Alarm_IRQHandler(void) {
    if (EXTI->PR & (1u << 17)) EXTI->PR = (1u << 17);   /* 清EXTI线17 */
    RTC->CRL &= (uint16_t)~RTC_CRL_ALRF;                /* 清闹钟标志 */
    s_by_rtc = true;
    g_wake_int = true;
    if (s_hiwdg.Instance == IWDG) HAL_IWDG_Refresh(&s_hiwdg);  /* 休眠不再饿死看门狗 */
}

/* ==================================================================
 * 低功耗RTC/时钟操作（HAL PWR + 寄存器级RTC/EXTI）
 * ================================================================== */
static uint16_t s_rtc_prescaler = 32767u;

/**
 * @brief RTC唤醒源初始化（仅一次）
 * @remark 优先LSE(32.768kHz)，无晶振回退LSI(~40kHz)；使能EXTI17+RTC闹钟中断 */
void lowPowerRtcInit() {
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    if (RCC->BDCR & RCC_BDCR_RTCEN) return;            /* 已初始化 */

    /* 尝试 LSE */
    RCC->BDCR |= RCC_BDCR_LSEON;
    uint32_t t = 0;
    while (!(RCC->BDCR & RCC_BDCR_LSERDY) && t++ < 2000000u) { __NOP(); }
    if (RCC->BDCR & RCC_BDCR_LSERDY) {
        RCC->BDCR = (RCC->BDCR & (uint32_t)~RCC_BDCR_RTCSEL) | RCC_BDCR_RTCSEL_LSE;
        s_rtc_prescaler = 32767u;
    } else {                                            /* 回退 LSI */
        RCC->CSR |= RCC_CSR_LSION;
        t = 0;
        while (!(RCC->CSR & RCC_CSR_LSIRDY) && t++ < 2000000u) { __NOP(); }
        RCC->BDCR = (RCC->BDCR & (uint32_t)~RCC_BDCR_RTCSEL) | RCC_BDCR_RTCSEL_LSI;
        s_rtc_prescaler = 39999u;
    }
    RCC->BDCR |= RCC_BDCR_RTCEN;

    /* RTC: 预分频=1Hz, 计数清0 */
    RTC->CRL |= RTC_CRL_CNF;                            /* 进入配置 */
    RTC->PRLH = (uint16_t)((s_rtc_prescaler >> 16) & 0x0Fu);
    RTC->PRLL = (uint16_t)(s_rtc_prescaler & 0xFFFFu);
    RTC->CNTH = 0; RTC->CNTL = 0;
    RTC->CRL &= (uint16_t)~RTC_CRL_CNF;                 /* 退出配置 */
    while (!(RTC->CRL & RTC_CRL_RTOFF)) { __NOP(); }

    /* 使能闹钟中断 */
    RTC->CRL |= RTC_CRL_CNF;
    RTC->CRH |= RTC_CRH_ALRIE;
    RTC->CRL &= (uint16_t)~RTC_CRL_CNF;
    while (!(RTC->CRL & RTC_CRL_RTOFF)) { __NOP(); }

    /* EXTI17 (RTC闹钟) 上升沿唤醒STOP */
    EXTI->IMR  |= (1u << 17);
    EXTI->EMR  |= (1u << 17);
    EXTI->RTSR |= (1u << 17);
    NVIC_SetPriority(RTC_Alarm_IRQn, 2);
    NVIC_EnableIRQ(RTC_Alarm_IRQn);
}

/**
 * @brief 读取RTC计数(秒)（等待同步后读CNTH/CNTL）
 * @return 当前秒计数值 */
static uint32_t rtc_counter() {
    uint32_t t = 0;
    while (!(RTC->CRL & RTC_CRL_RSF)) { if (++t > 100000u) break; __NOP(); }
    return ((uint32_t)RTC->CNTH << 16) | (uint32_t)RTC->CNTL;
}

/**
 * @brief 设定RTC闹钟为 当前+sec 秒
 * @param sec 秒（最小1） */
void lowPowerSetAlarm(uint32_t sec) {
    if (sec == 0u) sec = 1u;
    uint32_t cur  = rtc_counter();
    uint32_t next = cur + sec;
    RTC->CRL |= RTC_CRL_CNF;
    RTC->ALRH = (uint16_t)(next >> 16);
    RTC->ALRL = (uint16_t)(next & 0xFFFFu);
    RTC->CRL &= (uint16_t)~RTC_CRL_CNF;
    while (!(RTC->CRL & RTC_CRL_RTOFF)) { __NOP(); }
}

/**
 * @brief 读取当前时间 */
uint32_t powerNowSeconds() { return rtc_counter(); }

/**
 * @brief 恢复72MHz系统时钟（STOP退出后调用）
 * @remark STOP退出后内核以HSI运行，需重启HSE→PLL→72MHz */
void lowPowerRestoreClock() {
    __HAL_RCC_HSE_CONFIG(RCC_HSE_ON);
    uint32_t t = 0;
    while (!__HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY) && t++ < 0x8FFFFu) { __NOP(); }
    __HAL_RCC_PLL_CONFIG(RCC_PLLSOURCE_HSE, RCC_PLL_MUL9);
    __HAL_RCC_PLL_ENABLE();
    t = 0;
    while (!__HAL_RCC_GET_FLAG(RCC_FLAG_PLLRDY) && t++ < 0x8FFFFu) { __NOP(); }
    RCC_ClkInitTypeDef c;
    c.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    c.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    c.APB1CLKDivider = RCC_HCLK_DIV2;
    c.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&c, FLASH_LATENCY_2);
}

bool lowPwrWakenByRtc() {
    bool r = s_by_rtc; s_by_rtc = false; return r;
}

/* ==================================================================
 * PowerMonitor 主体
 * ================================================================== */
/**
 * @brief 初始化：GPIO、看门狗、RTC、ADC基准、加载Flash配置 */
void PowerMonitor::begin() {
    pinMode(PIN_SENSOR_PWR, OUTPUT);
    sensorPowerOn();                                   /* 默认持续供电(P-MOSFET高=供电) */
    pinMode(PIN_CHRG, INPUT_PULLUP);                   /* PB11 上拉输入 */
    pinMode(PIN_ADC_BATTERY, INPUT_ANALOG);            /* PA0 模拟输入 */
    pinMode(PIN_ADC_PRESSURE, INPUT_ANALOG);           /* PA6 模拟输入 */

    _vdd_mv   = 3300;
    _batt_v   = 0.0f;
    _batt_pct = 0;
    _charging = false;
    _sim_batt_v = -1.0f;
    _next_sample_at = millis();

    lowPowerRtcInit();
    loadConfig();
}

/**
 * @brief 初始化IWDG（约12s超时，见config.h说明） */
void PowerMonitor::iwdgInit() {
    s_hiwdg.Instance       = IWDG;
    s_hiwdg.Init.Prescaler = IWDG_PRESCALER_CFG;   /* PR=6 → /256 */
    s_hiwdg.Init.Reload    = IWDG_RELOAD;          /* ~12s (见config.h注释) */
    HAL_IWDG_Init(&s_hiwdg);
}

/** @brief 主循环喂狗 */
void PowerMonitor::iwdgFeed() { HAL_IWDG_Refresh(&s_hiwdg); }

/**
 * @brief 读VREFINT原始值并反算VDD
 * @return VDD(mV) */
uint16_t PowerMonitor::readVrefInt() {
    uint32_t raw = adcReadRaw(17u);
    if (raw == 0u || raw == 0xFFFFu) return _vdd_mv;
    return (uint16_t)((uint32_t)VREFINT_REF_MV * 4095u / raw);
}

/**
 * @brief 电压→电量% 查表插值
 * @param v 电池电压(V)
 * @return 0~100 */
int PowerMonitor::voltsToPercent(float v) {
    if (v >= BAT_TBL[0].v) return 100;
    if (v <= BAT_TBL[BAT_TBL_N - 1].v) return 0;
    for (uint8_t i = 0; i < BAT_TBL_N - 1; i++) {
        if (v <= BAT_TBL[i].v && v >= BAT_TBL[i + 1].v) {
            float k = (v - BAT_TBL[i + 1].v) / (BAT_TBL[i].v - BAT_TBL[i + 1].v);
            int pct = (int)(BAT_TBL[i + 1].pct + k * (BAT_TBL[i].pct - BAT_TBL[i + 1].pct));
            if (pct < 0) pct = 0; if (pct > 100) pct = 100;
            return pct;
        }
    }
    return 0;
}

/**
 * @brief 周期采样（内部1s节拍）：VDD、电池、充电状态 */
void PowerMonitor::update(uint32_t now) {
    if ((int32_t)(now - _next_sample_at) < 0) return;
    _next_sample_at = now + 1000u;
    sample();
}

void PowerMonitor::sample() {
    _vdd_mv = readVrefInt();

    if (_sim_batt_v > 0.0f) {                         /* 自检注入模式 */
        _batt_v = _sim_batt_v;
    } else {
        uint32_t raw = adcReadRaw(0u);                /* PA0=通道0 */
        if (raw != 0xFFFFu) {
            float vadc_mv = (float)raw * (float)_vdd_mv / 4095.0f;
            _batt_v = vadc_mv * BAT_DIVIDER / 1000.0f;
        }
    }
    _batt_pct = voltsToPercent(_batt_v);

#if CHARGING_ACTIVE_LOW
    _charging = (digitalRead(PIN_CHRG) == LOW);
#else
    _charging = (digitalRead(PIN_CHRG) == HIGH);
#endif
}

/* ---- 传感器电源门控 ---- */
void PowerMonitor::sensorPowerOn() {
#if SENSOR_PWR_ACTIVE_HIGH
    digitalWrite(PIN_SENSOR_PWR, HIGH);
#else
    digitalWrite(PIN_SENSOR_PWR, LOW);
#endif
}
void PowerMonitor::sensorPowerOff() {
#if SENSOR_PWR_ACTIVE_HIGH
    digitalWrite(PIN_SENSOR_PWR, LOW);
#else
    digitalWrite(PIN_SENSOR_PWR, HIGH);
#endif
}

/**
 * @brief 进入STOP休眠 ms 毫秒（RTC闹钟唤醒），唤醒后恢复时钟
 * @param ms 睡眠时长 */
void PowerMonitor::sleepFor(uint32_t ms) {
    lowPowerSetAlarm((ms + 999u) / 1000u);
    g_wake_int = false;
    HAL_PWR_EnterSTOPMode(PWR_STOPENTRY_WFI, PWR_LOWPOWERREGULATOR_ON);
    lowPowerRestoreClock();                 /* 唤醒：恢复72MHz */
    g_wake_int = false;                     /* 只用于上层判定，此处归位 */
}

/* ==================================================================
 * Flash 掉电存储（模拟EEPROM，最后一页，寄存器级操作）
 * ================================================================== */
static void flashUnlock() {
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
}
static void flashLock() { FLASH->CR |= FLASH_CR_LOCK; }

/**
 * @brief 擦除一页
 * @param addr 页首地址
 * @return 成功 */
bool PowerMonitor::flashErasePage(uint32_t addr) {
    flashUnlock();
    while (FLASH->SR & FLASH_SR_BSY) { __NOP(); }
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR  = addr;
    FLASH->CR |= FLASH_CR_STRT;
    while (FLASH->SR & FLASH_SR_BSY) { __NOP(); }
    FLASH->SR |= FLASH_SR_PGERR | FLASH_SR_WRPRTERR | FLASH_SR_EOP; /* 清标志 */
    FLASH->CR &= (uint32_t)~FLASH_CR_PER;
    flashLock();
    return true;
}

/**
 * @brief 写入半字
 * @param addr 目标地址（对齐2）
 * @param data 数据
 * @return 成功 */
bool PowerMonitor::flashWriteHalf(uint32_t addr, uint16_t data) {
    flashUnlock();
    while (FLASH->SR & FLASH_SR_BSY) { __NOP(); }
    FLASH->CR |= FLASH_CR_PG;
    *(volatile uint16_t *)addr = data;
    while (FLASH->SR & FLASH_SR_BSY) { __NOP(); }
    if (FLASH->SR & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) {
        FLASH->SR |= FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
        FLASH->CR &= (uint32_t)~FLASH_CR_PG;
        flashLock();
        return false;
    }
    FLASH->SR |= FLASH_SR_EOP;
    FLASH->CR &= (uint32_t)~FLASH_CR_PG;
    flashLock();
    return true;
}

/**
 * @brief CRC32（简化多项式运算，非表驱动）
 * @param buf 数据指针
 * @param len 字节数
 * @return CRC32 */
uint32_t PowerMonitor::crc32(const uint8_t *buf, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
        }
    }
    return ~crc;
}

/**
 * @brief 从Flash加载配置（其magic/CRC不符则置默认并写回）
 * @return 是否Flash数据有效 */
void PowerMonitor::loadConfig() {
    const volatile SystemCfg *p =
        (const volatile SystemCfg *)CONFIG_FLASH_ADDR;
    if (p->magic != CONFIG_MAGIC) { saveConfig(); return; }
    SystemCfg tmp;
    memcpy(&tmp, (const void *)CONFIG_FLASH_ADDR, sizeof(SystemCfg));
    uint32_t crc = crc32((const uint8_t *)&tmp, sizeof(SystemCfg) - 4);
    if (crc != tmp.crc32) { saveConfig(); return; }
    g_cfg = tmp;                              /* 有效：覆盖默认值 */
}

/**
 * @brief 保存配置到Flash最后一页（先擦后写半字序列）
 * @return 无 */
void PowerMonitor::saveConfig() {
    g_cfg.magic = CONFIG_MAGIC;
    g_cfg.version = 1u;
    g_cfg.crc32 = 0u;
    g_cfg.crc32 = crc32((const uint8_t *)&g_cfg, sizeof(SystemCfg) - 4);

    if (flashErasePage(CONFIG_FLASH_ADDR)) {
        const uint8_t *src = (const uint8_t *)&g_cfg;
        uint32_t cnt = sizeof(SystemCfg) / 2;
        for (uint32_t i = 0; i < cnt; i++) {
            uint16_t hw = (uint16_t)(src[i * 2]) |
                          (uint16_t)(src[i * 2 + 1] << 8);
            if (!flashWriteHalf(CONFIG_FLASH_ADDR + i * 2, hw)) break;
        }
    }
}

/**
 * @brief 自检用：立即同步采样一次（不等待1s节拍） */
void PowerMonitor::sampleNow() { sample(); }

#endif /* ARDUINO_ARCH_ESP32 分支结束 */