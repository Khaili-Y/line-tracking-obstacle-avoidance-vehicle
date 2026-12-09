#pragma once
#include <Arduino.h>
#include "config.h"

/* 电池电压监测与占空比补偿（T25）。
 *
 * 分压点没接的时候 BATT_SENSE_ENABLE 保持 0：poll() 什么也不读，
 * compScale() 恒返回 1.0，整条补偿链路等于不存在，不会干扰行车。
 * 读数落在 VALID 区间之外一律判"未接"，同样返回 1.0 —— 绝不拿
 * 一个可疑的电压去放大占空比。 */
class Battery {
public:
    void  begin();
    void  poll(uint32_t now_ms);

    float volts()     const { return v_; }
    float compScale() const;
    bool  valid()     const { return valid_; }
    bool  low()       const { return valid_ && v_ < BATT_LOW_V; }
    uint32_t adcMv()  const { return adc_mv_; }   // 引脚上的原始毫伏，T25 用它反算分压比

private:
    float    v_       = 0.0f;
    uint32_t adc_mv_  = 0;
    bool     valid_   = false;
    uint32_t last_ms_ = 0;
};
