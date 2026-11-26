#pragma once
#include <Arduino.h>
#include "config.h"

/* 四路电机：左右各两台并联。
 * set() 输入 -MOTOR_MAX_DUTY..+MOTOR_MAX_DUTY，正值 = 前进。
 * 内部做三件事：限幅 → 死区补偿 → 变化率限制（软启动，防堵转电流冲击）。
 */
class Motor {
public:
    void begin();
    void set(int16_t left, int16_t right);
    void brake();                     /* 立即停车（不经过软启动） */

    int16_t lastLeft()  const { return cur_l_; }
    int16_t lastRight() const { return cur_r_; }

private:
    void applySide(uint8_t side, int16_t v);   /* side: 0=左 1=右 */

    int16_t cur_l_ = 0;
    int16_t cur_r_ = 0;
};
