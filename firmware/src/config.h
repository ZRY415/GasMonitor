/**
 * @file config.h
 * @brief 系统全部配置集中管理：引脚分配、报警阈值、采样周期、协议参数、功耗参数。
 *        所有宏均带注释说明取值含义与修改影响。被工程内所有模块包含。
 */
#ifndef __CONFIG_H__
#define __CONFIG_H__

#include <stdint.h>
#include <stdbool.h>

/* ==================================================================
 * 一、引脚分配
 *   分支一: ESP32-S3 (LILYGO T3-S3 V1.2 20230804) —— 当前主目标
 *   分支二: STM32F103C8T6 (BluePill) —— 保留旧环境
 *
 *  T3-S3 板载占用避让表（据 LilyGO 官方 pinmap，不可复用）:
 *   SX1262 : SCK=5 MISO=3 MOSI=6 NSS=7 RESET=8 BUSY=34 DIO1=33
 *   SSD1306(背面FPC屏) : SDA=18 SCL=17 (I2C, 0x3C) —— 本工程直接用它显示
 *   microSD: CS=13 MOSI=11 SCK=14 MISO=2 (不用SD卡, MISO=IO2 借作ADC)
 *   板载LED=37  电池分压ADC=IO1  USB=19/20  UART0=43/44
 *   strapping脚(慎用): 0/3/45/46   RTC GPIO(可深睡唤醒): 0~21
 * ================================================================== */
#if defined(ARDUINO_ARCH_ESP32)

/* ---- 串口（ESP32-S3 硬件串口可映射到任意引脚） ----
 * 全部迁至左侧排针（按官方 pin diagram 实际引出的空闲脚 15/16/12/47），
 * 避开右侧 IO36~48 嫌疑区。左侧排除项: 33/34/36/37=SX1262, 8=LoRa RESET,
 * 0=strapping/BOOT, 48=已分给继电器。
 * O2  = Serial1 → IO15/IO16 孔（顶部相邻）。
 *       接线方向：传感器 T(输出,白线)→IO16孔(板RX)，
 *                 传感器 R(输入,绿线)→IO15孔(板TX)。
 * CO2 = Serial2 → IO12/IO47 孔。
 *       三合一模组端子：A(模组RX)→IO12孔(板TX)，B(模组TX)→IO47孔(板RX)。 */
#define PIN_O2_TX          15
#define PIN_O2_RX          16
#define PIN_CO2_TX         12
#define PIN_CO2_RX         47

/* ---- 调试/遥测输出: USB CDC（板载 USB-C 直连电脑，无需 CH340） ---- */
#define DBG_SERIAL         Serial

/* ---- I2C: 板载 SSD1306(0x3C) 与 IP5306(0x75) 共用同一总线 ---- */
#define PIN_OLED_SCL       17
#define PIN_OLED_SDA       18
#define IP5306_I2C_ADDR    0x75u   /*!< 充放电芯片: 充电状态/禁轻载自动关机走I2C */

/* ---- 外接 OLED（ESP32-S3 第二路 I2C，Wire1） ----
 * OLED_BUS_SEL: 0=用板载屏(IO17/18)  1=用外接屏(IO48/IO35)
 * 外接屏接线：VCC→3V3  GND→G  SDA→IO48  SCL→IO35（SSD1306，地址 0x3C）
 * 两路 I2C 物理独立，板载屏接触不良不会影响外接屏 */
#define PIN_OLED_EXT_SDA   48
#define PIN_OLED_EXT_SCL   35
#define OLED_BUS_SEL       1u
/* 外接屏控制器类型：1=SH1106(1.3寸常见, 显存132列)  0=SSD1306(0.96寸, 128列)
 * 现象判断：整屏不亮→改用另一种；画面右侧缺一截或整体左移2列→列偏移不对 */
#define OLED_CTRL_SH1106   0u
/* 画面上下/左右颠倒时置 1（等价于把 0xA0/0xC0 换成 0xA1/0xC8） */
#define OLED_FLIP_180      1u

/* ---- 蜂鸣器（低电平有效，接 IO42） ---- */
#define PIN_BUZZER         42

/* ---- 四路继电器（高电平吸合） ----
 * CH1=氧气进气电磁阀  CH2=CO2进气电磁阀  CH3=涡轮风扇  CH4=泄压阀
 * 外接屏已固定在 IO48/IO35，继电器改用 38/39/40/41 */
#define PIN_RELAY_CH1      38
#define PIN_RELAY_CH2      39
#define PIN_RELAY_CH3      40
#define PIN_RELAY_CH4      41

/* ---- 状态指示: 板载LED IO37（极性以实测为准, 反了把 LED_ACTIVE_LOW 置1） ---- */
#define PIN_LED            37
#define LED_ACTIVE_LOW     0u

/* ---- ADC（ESP32-S3 ADC1 仅 GPIO1~GPIO10） ----
 * IO1: 板载电池分压(100k/100k→BAT_DIVIDER=2.0), 1S锂电 4.2V→2.1V
 * 本机无压力传感器; IO2(SD-MISO) 也未引出到排针, 不可借作ADC */
#define PIN_ADC_BATTERY    1
#define PIN_ADC_PRESSURE   2      /* 仅占位: 压力已禁用(PRESSURE_SENSOR_EN=0) */

/* ---- 电源门控 / 按键 ----
 * IO36: 排针空闲, 只作输出（IO33/34 内接LoRa DIO1/BUSY, 勿作输入）
 * IO0 : 按键=板载BOOT键(背面), 按下接地; RTC GPIO, 可作深睡 ext0 唤醒源
 * 充电检测走 IP5306 I2C(0x70 bit3), 无独立 CHRG 引脚 */
#define PIN_SENSOR_PWR     36
#define PIN_BTN            0

/* ---- 压力传感器开关: 本机未装, 0=压力恒为无效值, 不参与报警/自检判定 ---- */
#define PRESSURE_SENSOR_EN 0u

/* ---- WiFi 直连热点(供网页仪表盘, 不依赖路由器) ----
 * 网页本体烧在固件里(src/dashboard.html → wifi_dashboard.h), 打开IP即用 */
#define WIFI_AP_SSID_PREFIX   "GasMonitor-"  /*!< SSID=前缀+芯片ID后4位hex */
#define WIFI_AP_PASS          "12345678"     /*!< WPA2, 8位以上 */
#define WIFI_AP_CHAN          6              /*!< 2.4G信道 */
#define WIFI_PORT             80
#define WIFI_BOOT_WINDOW_MS   180000u        /*!< 冷启动后保活3min(无人连也开着) */
#define WIFI_IDLE_TIMEOUT_MS  120000u        /*!< 有访问后续命2min; 过期且非充电/报警→关无线电 */

#else /* ---- STM32F103 BluePill 保留 ---- */

/* ---- 串口 ----
 * USART1 : PA9=TX(去氧气传感器RX)  PA10=RX(氧气传感器TX, 经1k/2k分压)
 * USART3 : PB10=TX(去CO2传感器A脚=RX) PB11=RX(CO2传感器B脚=TX, 经1k/2k分压)
 *          USART3 在 C8T6 上原生引脚就是 PB10/PB11，无需重映射。
 * 移植说明(BluePill)：NUCLEO 版 CO2 曾用 PC10/PC11(部分重映射)，回迁 BluePill
 *          后改回原生 PB10/PB11；按键/充电检测相应挪至 PA8/PB5。
 */
#define PIN_O2_TX          PA9
#define PIN_O2_RX          PA10
#define PIN_CO2_TX         PB10
#define PIN_CO2_RX         PB11

/* ---- 调试/遥测输出串口 ----
 * Serial2(USART2, PA2/PA3) → 外接 USB-TTL(CH340)：CH340-RX 接 PA2(TX)，
 * CH340-TX 接 PA3(RX)，共地。电脑端即 CH340 的 COM 口，115200-8N1。
 * 改此宏即可整体切换调试输出通道。
 */
#define DBG_SERIAL         Serial2

/* ---- I2C1 驱动 OLED (SSD1306 0x3C) ---- */
#define PIN_OLED_SCL       PB6
#define PIN_OLED_SDA       PB7

/* ---- 报警 / 联动输出 ---- */
#define PIN_BUZZER         PB0   /*!< 蜂鸣器模块 I/O（默认低电平有效，输出0鸣响） */
#define PIN_RELAY_CH1      PB1   /*!< 继电器1=总报警联动（高电平吸合） */
#define PIN_RELAY_CH2      PB2   /*!< 继电器2=缺氧→制氧机 */
#define PIN_RELAY_CH3      PB3   /*!< 继电器3=CO2超标→排风 */
#define PIN_RELAY_CH4      PB4   /*!< 继电器4=预留 */

/* ---- 状态指示 ---- */
/* BluePill 板载 LED=PC13，低电平点亮（约3mA，够做指示灯）。
 * 若实测亮灭相反，把 main.cpp 中 PIN_LED 的 LOW/HIGH 对调即可。 */
#define PIN_LED            PC13
#define LED_ACTIVE_LOW     1u

/* ---- ADC ---- */
#define PIN_ADC_BATTERY    PA0   /*!< 电池+经100k/100k分压(7.4V->3.7V) 测电压换算电量 */
#define PIN_ADC_PRESSURE   PA6   /*!< MPX5700AP VOUT 经150k/100k分压+100nF滤波 */

/* ---- 电源门控 / 按键 / 充电 ---- */
#define PIN_SENSOR_PWR     PA1   /*!< P-MOSFET高侧开关驱动：高=给传感器供电(默认宏) */
#define PIN_BTN            PA8   /*!< 按键：短按显示/翻页，长按3s进入休眠(BluePill: PA8) */
#define PIN_CHRG           PB5   /*!< TP4056 CHRG：低电平=充电中（上拉输入）(BluePill: PB5) */

#endif /* ARDUINO_ARCH_ESP32 */

/* ---- 公共: 传感器电源门控极性 ----
 * P-MOSFET 高侧开关: 高电平=供电。若实际门控低有效, 改 0。 */
#define SENSOR_PWR_ACTIVE_HIGH 1u

/* ---- 公共: 继电器路数 ---- */
#define RELAY_CH_NUM       4u

/* LED 电平宏（main.cpp 统一使用，避免硬编码极性） */
#if LED_ACTIVE_LOW
#define LED_ON_LEVEL   LOW
#define LED_OFF_LEVEL  HIGH
#else
#define LED_ON_LEVEL   HIGH
#define LED_OFF_LEVEL  LOW
#endif

/* ---- 预留接口（本次不使用，仅占位说明） ----
 * PB10/PB11: 已用于CO2传感器(USART3 原生引脚)
 * SPI1   : PA4/PA5/PA7 —— 预留给SD卡（PA6已用于压力表ADC；PA5为普通IO可用）
 * GPIO   : PB8/PB9/PB12/PB13/PB14/PB15
 *          —— 预留给CO2电磁阀、排风扇PWM调速、主/备氧机继电器、4路状态LED
 */

/* ==================================================================
 * 二、传感器通信参数
 * ================================================================== */
#define O2_USART_BAUD      9600u    /*!< 氧气传感器默认波特率（4MZ-HH 出厂 9600） */
#define CO2_USART_BAUD     9600u    /*!< CO2 模组默认波特率（MH-Z19/推帧模组均默认 9600） */

/* ---- 上电通信自适应探测 ----
 * O2/CO2 各自在首次上电（NVS 无成功记录）时，按候选波特率逐个"发查询/收帧"探测，
 * 命中即以该波特率锁定并写入 NVS，之后每次启动直接使用（不再耗时探测）。
 * 探测失败回落到 9600 继续常规运行；不会改变传感器内部参数，仅切换 MCU 侧 UART。 */
#define SENSOR_BAUD_AUTO    1u      /*!< 1=启用波特率自适应；0=固定用上面的默认值 */

#define O2_QUERY_PERIOD_MS  500u    /*!< O2 主动查询周期 ≤500ms/次 */
#define QUERY_TIMEOUT_MS    300u    /*!< 查询应答超时：超时丢弃本次(非阻塞) */

#define O2_OFFLINE_MS       2000u   /*!< O2 连续无有效帧 2s → 判离线 */
#define CO2_OFFLINE_MS      12000u  /*!< CO2 连续无有效帧 12s → 判离线(该模组约6~7s推一帧) */

/* ---- CO2 模组类型兼容（实物已确认为三合一推帧，MH-Z19 仅作降级兼容） ----
 *  1) 三合一(TVOC/甲醛/CO2) 2C E4 模组：上电先广播约 3 帧自检数据(全零)，
 *     之后转入问答模式等待主机查询——若无人发查询则永久静默(实测)；
 *  2) MH-Z19 系列 NDIR：主机需周期发"读浓度"查询，模组回 9 字节 FF 86 帧。
 * 查询策略：推帧流持续时只收不查；推帧中断(3s 无帧)或协议未识别时，
 * 恢复按 CO2_QUERY_SILENT_MS 周期发 MH-Z19 查询试探兜底。 */
#define CO2_QUERY_PERIOD_MS  1000u  /*!< MH-Z19 读浓度查询周期（规格建议 ≤2s） */
#define CO2_QUERY_TIMEOUT_MS  400u  /*!< 单次查询应答超时 */
#define CO2_QUERY_SILENT_MS  3000u  /*!< 推帧断流判定/查询兜底周期（推帧周期约1s） */

/* ---- O2 输出模式兜底 ----
 * 4MZ-HH 除标准 Modbus 外还有"简易协议"模式。若模组当前处于简易协议/主动上报，
 * 主机的 Modbus 查询会被忽略（现象=完全收不到字节）。连续无应答时发送规格书
 * 2.5 节命令切回"被动查询(标准 Modbus)"，该命令只改模组通信模式，不改量程/标定。 */
#define O2_MODE_RECOVER_EN     1u    /*!< 1=无应答时自动切回标准 Modbus 模式 */
#define O2_MODE_RECOVER_MS  6000u    /*!< 上电/持续无应答多久后尝试一次 */
#define O2_MODE_RECOVER_MAX    3u    /*!< 最多尝试次数（成功收到有效帧后不再发） */

#define MEDIAN_WINDOW       5u      /*!< 滑动中值滤波窗口(5)，与范围过滤/校验构成三级保障 */

/* 主动查询命令帧（按实际传感器型号可改）：
 *  - O2: 4MZ-HH 系列电化学模组，标准 Modbus-RTU（功能码0x03）。
 *    查询帧由 o2_sensor.cpp 运行时生成：读寄存器0(单位/小数位)+寄存器1(浓度)，
 *    地址 O2_MODBUS_ADDR，CRC16 自动附加。9600 8N1。应答锁帧不校验从站地址
 *    （单总线单传感器），任意地址 + 合法 CRC 即接收，避免因地址被改而"不出数据"。
 *  - CO2: 同时兼容 MH-Z19 查询应答(FF 86) 与三合一 2C E4 主动推帧。 */
#define O2_QUERY_ACTIVE     1u
#define O2_MODBUS_ADDR      0x01u   /*!< 4MZ-HH 出厂默认 Modbus 从站地址 */

/* MH-Z19 读浓度查询: FF 01 86 00 00 00 00 00 79（9字节）
 * MH-Z19 应答:       FF 86 HI LO 00 00 00 00 CS，9字节，
 *   校验 CS = (0x100 - (B1+B2+...+B7)) & 0xFF（B0=0xFF 不参与） */
#define MHZ19_FRAME_LEN     9u
#define MHZ19_HDR0          0xFFu
#define MHZ19_HDR1          0x86u

/* CO2 单位换算：ppm → mg/m³（标准状况 CO2 1ppm≈1.964mg/m³） */
#define CO2_PPM_TO_MG_M3    1.964f

/* 炜盛(Winsen)通用9字段协议参数（帧头0xFF，共10字节==表头+8字段+校验，字段列表见设计说明） */
#define WINSEN_FRAME_LEN    10u
#define WINSEN_HDR          0xFFu
/* 三合一(TVOC+甲醛+CO₂)模组被动推帧协议(2C E4)
 * 帧结构: [0]=0x2C [1]=0xE4 [2..3]=TVOC [4..5]=CH2O [6..7]=CO₂(ppm) [8]=校验和
 * 校验: (B1+B2+...+B8) & 0xFF == B9（普通累加和，非补码）
 * 浓度: CO₂(ppm)=(f[6]<<8)|f[7]，再×1.964→mg/m³
 * 量程: CO₂ 350-2000ppm（≈687-3928mg/m³），TVOC/CH2O 单位 µg/m³ */
#define GAS3IN1_FRAME_LEN   9u
#define GAS3IN1_HDR0        0x2Cu
#define GAS3IN1_HDR1        0xE4u

/* 传感器自身休眠指令（优先使用，省电；PA1 门控作总断电兜底）。
 * 若所用模块不支持，保持以下宏为 0 即可自动跳过。 */
#define O2_USE_SENSOR_SLEEP  0u

/* ==================================================================
 * 三、数据合理性范围（超范围按无效处理，含3%裕量）
 * ================================================================== */
#define O2_RANGE_MIN      0.0f
#define O2_RANGE_MAX      25.0f      /* O2: 0~25 %VOL（规格0~~25含裕量） */
#define CO2_RANGE_MAX     10000.0f   /* CO2: 0~10000 mg/m³ */
#define PRESSURE_RANGE_MAX 0.70f     /* 压力: 0~0.7 MPa（量程0.6+3%裕量） */

/* ==================================================================
 * 四、报警阈值与去抖（Level1=单次超阈立即预警≈≤200ms，Level2=连续3次确认）
 * ================================================================== */
#define ALARM_CONFIRM_COUNT 3u       /*!< 连续超阈确认次数：3×采样窗≈1.5s，联动只在Level2 */

#define O2_ALARM_MIN     19.5f       /*!< O2 缺氧阈值 %VOL */
#define O2_ALARM_MAX     23.0f       /*!< O2 富氧阈值 %VOL */
#define O2_RELEASE_MIN   20.0f       /*!< 解除下限（回差） */
#define O2_RELEASE_MAX   22.5f       /*!< 解除上限（回差） */

#define CO2_ALARM_MAX    1000.0f     /*!< CO2 超标阈值 mg/m³ */
#define CO2_RELEASE_MAX  900.0f      /*!< CO2 解除阈值（回差） */

#define PRESS_ALARM_LOW  0.05f       /*!< 低压报警(管线不出气) MPa */
#define PRESS_ALARM_HIGH 0.50f       /*!< 高压报警 MPa */
#define PRESS_RELEASE_LOW  (PRESS_ALARM_LOW  + 0.02f) /* 低压解除=阈值+0.02 */
#define PRESS_RELEASE_HIGH (PRESS_ALARM_HIGH - 0.02f) /* 高压解除=阈值-0.02 */

/* ==================================================================
 * 五、继电器联动
 * ================================================================== */
#define RELAY_HOLD_MS     5000u      /*!< 报警解除后继电器保持吸合 ≥5s 再释放 */

/* ==================================================================
 * 六、低功耗 / 电池 / 充电
 * ================================================================== */
#define WAKE_PERIOD_MS    10000u     /*!< RTC 唤醒周期 10s（STOP休眠） */
#define ALARM_READ_PERIOD_MS 1000u   /*!< 报警态常读模式：1s 一次 */
#define ALARM_RETURN_DELAY_MS 30000u /*!< 报警解除后 30s 再恢复间歇模式 */

#define O2_STABILIZE_MS   200u       /*!< 唤醒后O2传感器预热等待 */
#define CO2_STABILIZE_MS  500u       /*!< 唤醒后CO2传感器预热等待 */

#define DISPLAY_DEFAULT_ON 1u        /*!< 上电默认OLED常开；设0则短按点亮(省电) */
#define DISPLAY_AUTO_OFF_MS 30000u   /*!< 手动点亮后无操作自动熄屏时间 */
#define DISPLAY_OFF_IN_SLEEP 1u      /*!< 休眠时点灭屏幕(靠PA1断电之外节省屏幕功耗) */
#define DEMO_NO_SLEEP 1u             /*!< 演示模式: ESP32不深睡, 屏幕常亮(设0恢复间歇休眠) */

#define BAT_DIVIDER       2.0f       /*!< 电池分压系数 100k/100k → ×2
                                           (ESP32: 板载IO1分压,1S 4.2V→2.1V; STM32: 2S 7.4V→3.7V) */
#define BATT_LOW_PERCENT  20.0f      /*!< 低电量报警阈值 % */
#define BATT_LOW_BEEP_MS  30000u     /*!< 低电量时蜂鸣器每30s短响一次 */
#if defined(ARDUINO_ARCH_ESP32)
/* 1S 锂电（实测电池座空载 ~4.2V） */
#define BATT_SHUTDOWN_V   3.30f      /*!< 电池<3.3V(负载)强制休眠; IP5306硬件另有二级保护 */
#else
/* 2S 锂电（7.4V 标称） */
#define BATT_SHUTDOWN_V   6.0f       /*!< 电池<6.0V 强制进入休眠(防过放) */
#endif

#define CHARGING_ACTIVE_LOW 1u       /*!< PB11: 0=充电中(TP4056 CHRG 开漏) */

#define VDD_OK_MIN_MV     3135u       /*!< 3.3V±5% 下限: 3.135V */
#define VDD_OK_MAX_MV     3465u       /*!< 3.3V±5% 上限: 3.465V */
#define VREFINT_REF_MV    1200u       /*!< STM32F103 内部基准 1.20V */

/* 5V 轨监测：PA0 与电池采样同脚，物理上只能接一路。
 *   - 1: 监测5V轨(PA0改接10k/10k分压)  0: 监测电池(默认, 100k/100k分压)
 * 二者互斥，切换需同时改硬件与宏。 */
#define PWR_5V_MONITOR_EN  0u

/* 看门狗：独立看门狗 IWDG 超时默认约12s —— 与 10s 休眠兼容（见 README 说明；
 * 若改小 WAKE_PERIOD_MS 请同步调小本值，须满足: 超时 > 休眠时长+唤醒处理时长） */
#if defined(ARDUINO_ARCH_ESP32)
/* ESP32: 任务看门狗 TWDT。注意深睡唤醒=复位重启, 休眠期间无需喂狗;
 * 超时只需覆盖唤醒后单次采样窗(传感器预热+查询超时 ≈ 2s), 取12s留裕量 */
#define WDT_TIMEOUT_S      12u
#else
#define IWDG_PRESCALER_CFG   6u      /*!< IWDG 预分频PR值: 6 → /256 (LSI 40kHz→156Hz) */
#define IWDG_RELOAD          1871u   /*!< 重装载值: 156Hz×1871 ≈ 12.0s (≤4095) */
#endif

/* ==================================================================
 * 七、蜂鸣器类型与电平
 * ================================================================== */
#define BUZZER_PASSIVE     0u        /*!< 0=有源蜂鸣器(电平驱动) 1=无源(用tone()输出1kHz) */
#define BUZZER_ACTIVE_LOW  1u        /*!< 低电平触发: 输出0鸣响, 输出1静音(实测确认) */
#define BUZZER_ALARM_FREQ  1000u     /*!< 无源蜂鸣器输出频率 Hz */

/* ==================================================================
 * 八、掉电存储配置
 *   ESP32-S3: NVS(Preferences, 命名空间"gasm") —— 由 power_monitor 实现,
 *             无需地址; 存储介质为 flash NVS 分区, 自带磨损均衡。
 *   STM32   : 模拟EEPROM, 最后一页（地址如下）
 * ================================================================== */
#if !defined(ARDUINO_ARCH_ESP32)
#include "stm32f1xx.h"
#define CONFIG_FLASH_ADDR  0x0800FC00u  /*!< F103C8 64KB，最后一页(1KB)；NUCLEO 128KB 版为 0x0801FC00 */
#endif
#define CONFIG_MAGIC       0x47534D55u  /*!< 校验魔数 "GASM"U */

/* ==================================================================
 * 九、运行态配置结构体（默认值=本文件宏；运行时从Flash加载并覆盖）
 * ================================================================== */
typedef struct {
    uint32_t magic;              /* 合法性魔数 */
    uint16_t version;            /* 配置版本 */
    /* 报警阈值副本（可由自检/校准修改并写回Flash） */
    float    o2_min;
    float    o2_max;
    float    o2_rel_min;
    float    o2_rel_max;
    float    co2_max;
    float    co2_rel_max;
    float    press_low;
    float    press_high;
    /* 压力表两点标定：大气零点原始ADC(计数)，斜率固定由公式给出 */
    uint16_t press_zero_raw;
    uint32_t crc32;              /* 数据校验 */
} SystemCfg;

extern SystemCfg g_cfg;          /*!< 全局配置实例，power_monitor 负责加载/保存 */

/* ==================================================================
 * 十、通用小工具（随config.h分发，供各模块使用）
 * ================================================================== */
/* ADC 单通道读取:
 *  - STM32: 寄存器级 ADC1 单次转换, 返回 12bit 原始计数(0~4095)
 *  - ESP32: 出厂校准 eFuse 换算, 直接返回 毫伏(mV)，无需 VDD 反算
 * @param ch STM32=ADC通道号0~17 / ESP32=GPIO编号
 * @return STM32: 原始计数(超时0xFFFF); ESP32: 毫伏值
 */
#if defined(ARDUINO_ARCH_ESP32)
static inline uint32_t adcReadRaw(uint32_t ch) {
    return (uint32_t)analogReadMilliVolts((uint8_t)ch);
}
#else
static inline uint32_t adcReadRaw(uint32_t ch) {
    if (ch > 17u) return 0;
    if ((RCC->APB2ENR & RCC_APB2ENR_ADC1EN) == 0u) RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC1->CR2 &= ~(ADC_CR2_CONT | ADC_CR2_EXTTRIG);   /* 单次转换、软件触发 */
    ADC1->SQR3 = (uint32_t)(ch & 0x1Fu);              /* 规则通道=ch, 排序1 */
    /* 采样时间: 内通道(16/17)用239.5cyc保证VREFINT稳定，外部用55.5cyc */
    if (ch >= 16u) {
        ADC1->SMPR1 &= ~(7u << ((ch - 10u) * 3u));
        ADC1->SMPR1 |=  (7u << ((ch - 10u) * 3u));    /* 111 = 239.5周期 */
        ADC1->CR2    |= ADC_CR2_TSVREFE;              /* 使能温度/VREFINT */
    } else if (ch <= 9u) {
        ADC1->SMPR2 &= ~(7u << (ch * 3u));
        ADC1->SMPR2 |=  (5u << (ch * 3u));            /* 101 = 55.5周期 */
        ADC1->CR2    &= ~ADC_CR2_TSVREFE;
    } else {
        ADC1->SMPR1 &= ~(7u << ((ch - 10u) * 3u));
        ADC1->SMPR1 |=  (5u << ((ch - 10u) * 3u));
        ADC1->CR2    &= ~ADC_CR2_TSVREFE;
    }
    ADC1->CR2 |= ADC_CR2_ADON;                        /* 使能ADC */
    volatile uint32_t t = 200u;
    while (t-- > 0u) __NOP();                          /* 等待内部稳定 */
    ADC1->SR   &= ~ADC_SR_STRT;
    ADC1->CR2  |= ADC_CR2_SWSTART;                    /* 启动转换 */
    t = 100000u;
    while ((ADC1->SR & ADC_SR_EOC) == 0u) { volatile uint32_t nop = 0u; (void)nop; if (--t == 0u) break; }
    if ((ADC1->SR & ADC_SR_EOC) == 0u) return 0xFFFFu; /* 超时=无效 */
    uint32_t v = (uint32_t)(ADC1->DR & 0xFFFFu);
    return v;
}
#endif /* ARDUINO_ARCH_ESP32 */

/* 简易 float→字符串，无依赖(避开printf的%f问题)
 * @brief 将浮点数格式化为固定小数位字符串
 * @param out 输出缓冲区(至少带+dec+2 字节)
 * @param val 输入浮点
 * @param dec 小数位数(0~3)
 * @return 写入的字符数 */
static inline int fmt_float(char *out, float val, int dec) {
    if (out == 0) return 0;
    if (val < 0.0f) { *out++ = '-'; val = -val; }
    long ipt = (long)val;
    int   n = 0;
    char  tmp[16];
    /* 处理整数部分 */
    if (ipt == 0) { tmp[n++] = '0'; }
    while (ipt > 0) { tmp[n++] = (char)('0' + (ipt % 10)); ipt /= 10; }
    while (n > 0)  { *out++ = tmp[--n]; }
    /* 小数部分 */
    if (dec > 0) {
        *out++ = '.';
        float frac = val - (long)val;
        for (int i = 0; i < dec; i++) {
            frac *= 10.0f;
            int d = (int)frac;
            if (d > 9) d = 9;
            *out++ = (char)('0' + d);
            frac -= d;
        }
    }
    *out = '\0';
    return dec + 1; /* 近似长度，实际以strlen为准 */
}

#endif /* __CONFIG_H__ */