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
#if USE_ULTRASONIC
    float previousMm(uint8_t which) const { return previous_[which]; }
    uint32_t sampleAgeUs(uint8_t which) const { return micros() - sampled_us_[which]; }
#endif
    bool ready() const {
#if USE_ULTRASONIC
        const uint32_t now = micros();
        return completed_[0] && completed_[1] &&
               now - sampled_us_[0] < US_STALE_US && now - sampled_us_[1] < US_STALE_US;
#else
        return true;
#endif
    }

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
    float previous_[2] = {IR_NO_TARGET, IR_NO_TARGET};
    uint32_t sampled_us_[2] = {0, 0};
    bool completed_[2] = {false, false};  // 正常无回波也算完成；未采样、卡高和过期不能放行。
#else
    float lutToMm(uint16_t adc) const;

    float filt_[2] = { -1.0f, -1.0f };   /* 一阶滤波，-1 表示未初始化 */
#endif
};
