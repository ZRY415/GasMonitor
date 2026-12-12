/**
 * @file selftest.h
 * @brief 自检模式：上电5s内串口输入 TEST 进入，或 -D TEST_MODE 直接进入。
 *        逐项执行并输出 PASS/FAIL 汇总报告（九项）。
 */
#ifndef __SELFTEST_H__
#define __SELFTEST_H__

#include <Arduino.h>
#include "config.h"

class SelfTest {
public:
    /** @brief 开始运行自检（阻塞式，结束时打印汇总） */
    void run();
    /** @brief 供主循环轮询的串口命令检测入口 */
    void poll(uint32_t now);

private:
    bool _bootWindow(uint32_t now);   /*!< 上电5s窗口是否有效 */
    uint32_t _boot_at;
    bool _running;
    uint8_t _pass, _fail;

    void report(const char *name, bool ok, uint32_t ms);

    /* 九项测试实现 */
    bool testPressureRead();          /*!< 1 压力表读取 */
    bool testSensorRead();            /*!< 2 传感器读取 */
    bool testDisplay();               /*!< 3 显示测试 */
    bool testAlarmLogic();            /*!< 4 报警逻辑注入 */
    bool testLinkage();               /*!< 5 设备联动 */
    bool testRecovery();              /*!< 6 异常恢复 */
    bool testLowPower();              /*!< 7 低功耗 */
    bool testBatteryMeter();          /*!< 8 电量监测 */
    bool testCharging();              /*!< 9 充电 */
};

extern SelfTest g_selftest;

#endif /* __SELFTEST_H__ */