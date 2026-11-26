#pragma once
#include <Arduino.h>
#include "config.h"

/* 红外测距：模拟型走 ADC 查表，数字型走 GPIO
 * readMm(0) = 左，readMm(1) = 右；无目标返回 IR_NO_TARGET */
class RangeSensor {
public:
    void  begin();
    float readMm(uint8_t which);

private:
    float lutToMm(uint16_t adc) const;

    float filt_[2] = { -1.0f, -1.0f };   /* 一阶滤波，-1 表示未初始化 */
};
