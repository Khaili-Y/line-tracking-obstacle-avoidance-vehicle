#pragma once
#include <Arduino.h>
#include "algo/line_pos.h"
#include "config.h"

// 8 路数字灰度，AD0/AD1/AD2 选址后读取单路 OUT。
class Gray8 {
public:
    void begin();
    void scan();
    const float* norm() const { return norm_; }
    const uint16_t* raw() const { return raw_; }

    void captureWhite();
    void captureBlack();
    bool calibrated() const { return cal_valid_; }

private:
    static uint8_t readChannel(uint8_t channel);
    static uint8_t captureLevels(bool& stable);

    uint16_t raw_[GRAY_N] = {0};
    float norm_[GRAY_N] = {0};
    uint8_t white_ = 0;
    uint8_t black_ = 0;
    bool white_valid_ = false;
    bool cal_valid_ = false;
};
