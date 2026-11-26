#pragma once
#include <Arduino.h>
#include "config.h"
#include "algo/line_pos.h"

/* 8 路灰度：AD0/AD1/AD2 三位地址选通 + 单路模拟 OUT（8 选 1 分时采样） */
class Gray8 {
public:
    void begin();
    void scan();                       /* 扫一遍 8 路，约 0.9 ms */

    const float*    norm() const { return norm_; }   /* 0 = 白，1 = 黑 */
    const uint16_t* raw()  const { return raw_;  }

    /* 现场标定：把车放白布 → calw；放黑线上 → calb */
    void captureWhite();
    void captureBlack();
    bool calibrated() const { return cal_valid_; }

private:
    static void selectChannel(uint8_t idx);

    uint16_t raw_[GRAY_N]   = {0};
    float    norm_[GRAY_N]  = {0};
    uint16_t white_[GRAY_N] = {3000};
    uint16_t black_[GRAY_N] = {800};
    bool     cal_valid_     = false;
};
