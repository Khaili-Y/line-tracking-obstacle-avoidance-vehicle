#include "algo/tracker.h"
#include "config.h"

#if LINE_FOLLOW_ONLY
// 单路和相邻两路的离散跳变可能把 15 mm 和 20 mm 交替读出。
// 内轮先减到零，在这段需求区间保持零指令，再逐渐反转。
constexpr float LINE_FOLLOW_COAST_BEGIN = 0.60f;
constexpr float LINE_FOLLOW_COAST_END = 0.65f;
constexpr float TIGHT_TURN_BEGIN = 0.34f;
constexpr float TIGHT_INSIDE_FORWARD_REDUCTION = 0.30f;
constexpr float TIGHT_OUTSIDE_MAX_RATIO = 1.40f;
constexpr float TIGHT_REVERSE_MAX_RATIO = 0.82f;
constexpr float TIGHT_REVERSE_RAMP_BOOST = 0.60f;
#endif

void Tracker::reset() {
    prev_e_ = 0.0f;
    race_rate_ = 0.0f;
    first_  = true;
}

void Tracker::setGains(float kp, float kd) {
    pd_.setGains(kp, kd);
    pd_.setLimit(STEER_MAX);
}

void Tracker::setBaseSpeed(float v) {
    base_v_ = clampf(v, 0.0f, 1.0f);
}

Tracker::Cmd Tracker::step(float pos_mm, float offset_mm, float speed_scale, float dt, bool race_pace) {
    /* 控制目标：让 pos 收敛到 offset。
     * 障碍在右时 offset 取正 → 车向左移动 → 线看上去偏右，正好对上。 */
    float e = pos_mm - offset_mm;

    float de = 0.0f;
    if (!first_ && dt > 1e-4f) de = (e - prev_e_) / dt;
    first_  = false;
    prev_e_ = e;

    if (race_pace) {
        // 数字探头的线位会阶跃，滤掉 D 项的一拍尖峰，居中时清除历史。
        race_rate_ += dt / (RACE_D_FILTER_SEC + dt) * (de - race_rate_);
        if (e == 0.0f) race_rate_ = 0.0f;
        de = race_rate_;
    }
    const float u = pd_.step(e, de);

    if (race_pace) {
        const int16_t cruise = straight(base_v_ * speed_scale).left;
        if (cruise <= 0) return {0, 0};

        const float demand = fabsf(u) / STEER_MAX;
#if LINE_FOLLOW_ONLY
        // 直道按驱动的总 PWM 预算预留余量，进弯后把更多 PWM 留给外侧。
        const int16_t drive = clamp_i16(cruise, 0, MOTOR_SUM_MAX / 2);
        if (demand <= TURN_DEADBAND_DEMAND) return {drive, drive};

        const float gentle = clampf((demand - TURN_DEADBAND_DEMAND) /
                                    (TURN_SHARP_DEMAND - TURN_DEADBAND_DEMAND), 0.0f, 1.0f);
        const float sharp = clampf((demand - TURN_SHARP_DEMAND) /
                                   (1.0f - TURN_SHARP_DEMAND), 0.0f, 1.0f);
        const float coast = clampf((demand - TURN_SHARP_DEMAND) /
                                   (LINE_FOLLOW_COAST_BEGIN - TURN_SHARP_DEMAND), 0.0f, 1.0f);
        const float reverse = clampf((demand - LINE_FOLLOW_COAST_END) /
                                     (1.0f - LINE_FOLLOW_COAST_END), 0.0f, 1.0f);

        const float outside_ratio = 1.0f + (GENTLE_OUTSIDE_RATIO - 1.0f) * gentle +
                                    (TIGHT_OUTSIDE_MAX_RATIO - GENTLE_OUTSIDE_RATIO) * sharp;
        // 从缓弯末段就多收一点内轮，急弯仍经过零档，避免相邻探头跳变时来回反转。
        const float tight_entry = clampf((demand - TIGHT_TURN_BEGIN) /
                                         (TURN_SHARP_DEMAND - TIGHT_TURN_BEGIN), 0.0f, 1.0f);
        const float forward_ratio = (1.0f - (1.0f - GENTLE_INSIDE_MIN) * gentle) *
                                    (1.0f - TIGHT_INSIDE_FORWARD_REDUCTION * tight_entry) * (1.0f - coast);
        const float reverse_ramp = reverse + TIGHT_REVERSE_RAMP_BOOST * reverse * (1.0f - reverse);
        // 正反向都按直行指令缩放，低速时保留同样的转向比例。
        const float inside_ratio = forward_ratio - TIGHT_REVERSE_MAX_RATIO * reverse_ramp;
        const int16_t outside = clamp_i16((int)lroundf(drive * outside_ratio), 0, MOTOR_MAX_PWM);
        const int16_t inside = (int16_t)lroundf(drive * inside_ratio);
#else
        // 比赛模式在急弯维持驱动保底，兼顾过起始带的低速阶段。
        int16_t outside = cruise;
        int16_t inside  = cruise;

        if (demand <= TURN_DEADBAND_DEMAND) {
            outside = inside = cruise;
        } else if (demand < TURN_SHARP_DEMAND) {
            const float t = (demand - TURN_DEADBAND_DEMAND) /
                            (TURN_SHARP_DEMAND - TURN_DEADBAND_DEMAND);
            const float outside_ratio = 1.0f + (GENTLE_OUTSIDE_RATIO - 1.0f) * t;
            const float inside_ratio  = 1.0f - (1.0f - GENTLE_INSIDE_MIN) * t;
            outside = clamp_i16((int)lroundf((float)cruise * outside_ratio), 0, MOTOR_MAX_PWM);
            inside  = clamp_i16((int)lroundf((float)cruise * inside_ratio), 0, MOTOR_MAX_PWM);
        } else {
            const float t = clampf((demand - TURN_SHARP_DEMAND) /
                                   (1.0f - TURN_SHARP_DEMAND), 0.0f, 1.0f);
            const float outside_ratio = SHARP_OUTSIDE_MIN_RATIO +
                                        (SHARP_OUTSIDE_MAX_RATIO - SHARP_OUTSIDE_MIN_RATIO) * t;
            const float reverse_ratio = SHARP_REVERSE_MIN_RATIO +
                                        (SHARP_REVERSE_MAX_RATIO - SHARP_REVERSE_MIN_RATIO) * t;
            const int16_t out_scaled = (int16_t)lroundf((float)cruise * outside_ratio);
            const int16_t rev_scaled = (int16_t)lroundf((float)cruise * reverse_ratio);
            outside = clamp_i16(out_scaled > SHARP_OUTSIDE_FLOOR ? out_scaled : SHARP_OUTSIDE_FLOOR,
                                0, MOTOR_MAX_PWM);
            inside  = -clamp_i16(rev_scaled > SHARP_REVERSE_FLOOR ? rev_scaled : SHARP_REVERSE_FLOOR,
                                 0, MOTOR_MAX_PWM);
        }
#endif
        return u >= 0.0f ? Cmd{outside, inside} : Cmd{inside, outside};
    }

    /* 速度规划：居中用直线档，偏离中心时降到弯道档后做差速。 */
    const float error_mm = fabsf(e);
    float speed = base_v_;
    if (LINE_FOLLOW_ONLY) {
        const float turn_speed = speed * LINE_FOLLOW_TURN_RATIO;
        const float blend = clampf(error_mm / LINE_FOLLOW_TURN_BLEND_MM, 0.0f, 1.0f);
        speed += (turn_speed - speed) * blend;
    }
    float vf = speed * speed_scale;
    vf *= (1.0f - CURVE_DERATE * clampf(error_mm / CURVE_REF_MM, 0.0f, 1.0f));

    int base = (int)(vf * (float)MOTOR_MAX_PWM + 0.5f);

    Cmd c;
    c.left  = clamp_i16(base + (int)u, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    c.right = clamp_i16(base - (int)u, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    if (LINE_FOLLOW_ONLY && error_mm >= LINE_FOLLOW_TURN_BLEND_MM && e * u > 0.0f) {
        // 转弯减速主要由内侧承担，外侧至少得到直行时可用的驱动。
        const int16_t straight_pwm = straight(base_v_ * speed_scale).left;
        const int16_t outside_floor = clamp_i16(straight_pwm, 0, MOTOR_SUM_MAX / 2);
        int16_t& outside = e > 0.0f ? c.left : c.right;
        outside = clamp_i16(outside, outside_floor, MOTOR_MAX_PWM);
    }
    return c;
}

Tracker::Cmd Tracker::straight(float v) {
    int base = (int)(clampf(v, 0.0f, 1.0f) * (float)MOTOR_MAX_PWM + 0.5f);
    Cmd c;
    c.left = c.right = clamp_i16(base, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    return c;
}
