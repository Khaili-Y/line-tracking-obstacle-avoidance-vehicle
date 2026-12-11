#pragma once
#include <math.h>

/* 循迹 PD，D 项用位置误差变化率。 */
class PD {
public:
    void setGains(float kp, float kd) { kp_ = kp; kd_ = kd; }
    void setLimit(float lim)          { lim_ = lim; }

    /* e  : 位置误差（mm），de : 误差变化率（mm/s） */
    float step(float e, float de, float d_limit = INFINITY) {
        const float d = fmaxf(-d_limit, fminf(kd_ * de, d_limit));
        float u = kp_ * e + d;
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
