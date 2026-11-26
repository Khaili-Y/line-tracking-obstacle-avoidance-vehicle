#include "algo/tracker.h"
#include "config.h"

void Tracker::reset() {
    prev_e_ = 0.0f;
    first_  = true;
}

void Tracker::setGains(float kp, float kd) {
    pd_.setGains(kp, kd);
    pd_.setLimit(STEER_MAX);
}

void Tracker::setBaseSpeed(float v) {
    base_v_ = clampf(v, 0.0f, 1.0f);
}

Tracker::Cmd Tracker::step(float pos_mm, float offset_mm, float speed_scale, float dt) {
    /* 控制目标：让 pos 收敛到 offset。
     * 障碍在右时 offset 取正 → 车向左移动 → 线看上去偏右，正好对上。 */
    float e = pos_mm - offset_mm;

    float de = 0.0f;
    if (!first_ && dt > 1e-4f) de = (e - prev_e_) / dt;
    first_  = false;
    prev_e_ = e;

    float u = pd_.step(e, de);

    /* 速度规划：误差大了先减速，急弯不冲出去 */
    float vf = base_v_ * speed_scale;
    vf *= (1.0f - CURVE_DERATE * clampf(fabsf(e) / CURVE_REF_MM, 0.0f, 1.0f));

    int base = (int)(vf * (float)MOTOR_MAX_DUTY + 0.5f);

    Cmd c;
    c.left  = clamp_i16(base + (int)u, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);
    c.right = clamp_i16(base - (int)u, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);
    return c;
}

Tracker::Cmd Tracker::straight(float v) {
    int base = (int)(clampf(v, 0.0f, 1.0f) * (float)MOTOR_MAX_DUTY + 0.5f);
    Cmd c;
    c.left = c.right = clamp_i16(base, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);
    return c;
}
