#pragma once
#include <math.h>

/* 通用 PD（本车没有编码器，速度不是必需的环，D 项用误差变化率代替） */
class PD {
public:
    void setGains(float kp, float kd) { kp_ = kp; kd_ = kd; }
    void setLimit(float lim)          { lim_ = lim; }

    /* e  : 位置误差（mm），de : 误差变化率（mm/s） */
    float step(float e, float de) {
        float u = kp_ * e + kd_ * de;
        if (u >  lim_) return  lim_;
        if (u < -lim_) return -lim_;
        return u;
    }

private:
    float kp_  = 8.0f;
    float kd_  = 0.4f;
    float lim_ = 330.0f;
};

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int16_t clamp_i16(int v, int lo, int hi) {
    return (int16_t)(v < lo ? lo : (v > hi ? hi : v));
}
