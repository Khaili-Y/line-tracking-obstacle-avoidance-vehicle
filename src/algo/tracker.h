#pragma once
#include <stdint.h>
#include "algo/pid.h"

/* 循迹控制律：位置 PD + 速度规划（误差越大越慢），输出左右占空比 */
class Tracker {
public:
    struct Cmd { int16_t left; int16_t right; };

    void  reset();
    void  setGains(float kp, float kd);
    void  setBaseSpeed(float v);          /* 占空比系数，1.0 = MOTOR_MAX_PWM */
    float baseSpeed() const { return base_v_; }

    /* pos_mm      : 线相对车中心位置，>0 线在右
     * offset_mm   : 期望的横向偏移（避障时用），控制目标变成 pos ≈ offset
     * speed_scale : 速度系数（1.0 = 基准速度）
     */
    Cmd   step(float pos_mm, float offset_mm, float speed_scale, float dt,
               bool race_pace = false);
    Cmd   straight(float v);              /* 盲走：丢弃循迹，直行 */

    float lastErr() const { return prev_e_; }

private:
    PD      pd_;
    float   race_rate_ = 0.0f;
    float   same_side_s_ = 0.0f;
    float   reverse_confirm_s_ = 0.0f;
    bool    inner_reversing_ = false;
    float   filtered_e_ = 0.0f;
    float   prev_e_   = 0.0f;
    bool    first_    = true;
    float   base_v_   = 0.0f;
};
