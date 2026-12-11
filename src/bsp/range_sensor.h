#pragma once
#include <Arduino.h>
#include "config.h"

/* 障碍检测：超声用 Trig/Echo，模拟红外走 ADC，数字红外走 GPIO。
 * readMm(0) = 左，readMm(1) = 右；无目标返回 IR_NO_TARGET */
class RangeSensor {
public:
    void  begin();
    void  poll();
    float readMm(uint8_t which);

private:
#if USE_ULTRASONIC
    static void echoInterrupt(void* context);
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    // 这些字段由 IRQ 和主循环共同访问，均在 lock_ 内读写。
    uint8_t active_ = 2;
    bool saw_rise_ = false;
    uint32_t rise_us_ = 0;
    uint32_t pulse_us_ = 0;
    // 以下只在主循环访问。
    uint8_t next_ = 0;
    uint32_t started_us_ = 0;
    bool started_ = false;
    float distance_[2] = {IR_NO_TARGET, IR_NO_TARGET};
    uint32_t sampled_us_[2] = {0, 0};
#else
    float lutToMm(uint16_t adc) const;

    float filt_[2] = { -1.0f, -1.0f };   /* 一阶滤波，-1 表示未初始化 */
#endif
};
