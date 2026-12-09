#pragma once
#include <Arduino.h>
#include "config.h"

// 四路串口电机驱动。set() 的单位是有符号的 PWM 千分比。
class Motor {
public:
    void begin();
    void set(int16_t left, int16_t right);
    void brake();

    int16_t lastLeft() const { return cur_l_; }
    int16_t lastRight() const { return cur_r_; }

private:
    void sendFrame(bool force);

    int16_t cur_l_ = 0;
    int16_t cur_r_ = 0;
    uint32_t last_frame_ms_ = 0;
    bool last_frame_moving_ = false;
};
