#include "algo/tracker.h"
#include "config.h"

#if USE_ULTRASONIC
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

#if LINE_FOLLOW_ONLY
constexpr float LINE_FOLLOW_STEER_DEADBAND = 0.025f;
constexpr float LINE_FOLLOW_CONFIRM_S = 0.045f;
constexpr float LINE_FOLLOW_TRANSIENT_STEER_REDUCTION = 0.55f;
constexpr float LINE_FOLLOW_EDGE_FILTER_S = 0.015f;
constexpr float LINE_FOLLOW_D_FILTER_S = 0.022f;
constexpr float LINE_FOLLOW_D_LIMIT = 40.0f;
constexpr float LINE_FOLLOW_CENTER_RATE_MAX = 300.0f; // mm/s，限制中心探头量化跳变
constexpr float LINE_FOLLOW_COAST_DEMAND = 0.53f;
constexpr float LINE_FOLLOW_TIGHT_COAST_DEMAND = 0.37f;
constexpr float LINE_FOLLOW_REVERSE_ENTER = 0.378f;
constexpr float LINE_FOLLOW_REVERSE_EXIT = 0.33f;
constexpr float LINE_FOLLOW_BOOST_START_MM = 12.5f;
constexpr float LINE_FOLLOW_REVERSE_START_MM = 19.0f;
constexpr float LINE_FOLLOW_REVERSE_FULL_MM = 20.0f;
constexpr float LINE_FOLLOW_RETURN_MM = 22.0f;
constexpr float LINE_FOLLOW_RETURN_MMPS = 110.0f;
constexpr float LINE_FOLLOW_REVERSE_CONFIRM_S = 0.015f;
constexpr float LINE_FOLLOW_TIGHT_START_MM = 15.0f;
constexpr float LINE_FOLLOW_TIGHT_FULL_MM = 30.0f;
constexpr float LINE_FOLLOW_OUTSIDE_CAP = 420.0f;
constexpr float LINE_FOLLOW_REVERSE_KNEE = 0.225f;  // 超过滑行门槛的转向需求，约对应 20 mm
constexpr float LINE_FOLLOW_REVERSE_TAIL = 0.45f;   // 从 20 mm 到满偏的剩余需求
#endif

void Tracker::reset() {
    prev_e_ = 0.0f;
    race_rate_ = 0.0f;
    same_side_s_ = 0.0f;
    reverse_confirm_s_ = 0.0f;
    inner_reversing_ = false;
    filtered_e_ = 0.0f;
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
    const float e = pos_mm - offset_mm;

    float measured = e;
#if LINE_FOLLOW_ONLY
    const bool same_side = race_pace && e * prev_e_ > 0.0f;
    const bool near_center = fabsf(e) < LINE_FOLLOW_TIGHT_START_MM &&
                             fabsf(prev_e_) < LINE_FOLLOW_TIGHT_START_MM;
    // 把居中也看作独立区间。穿越中线的首拍保留 D，连续居中一个滤波周期后清掉拖尾。
    const bool centered = e == 0.0f && prev_e_ == 0.0f && race_pace;
    same_side_s_ = (same_side || centered) ? fminf(same_side_s_ + dt, LINE_FOLLOW_CONFIRM_S) : 0.0f;
    // 最外侧单路/相邻两路会跳变约 5 mm。同侧外缘平滑，换侧立即跟随读数。
    if (same_side && fabsf(e) >= 20.0f && fabsf(prev_e_) >= 20.0f) {
        measured = filtered_e_ + dt / (LINE_FOLLOW_EDGE_FILTER_S + dt) * (e - filtered_e_);
    }
#endif
    float de = 0.0f;
    if (!first_ && dt > 1e-4f) de = (measured - filtered_e_) / dt;
    first_  = false;
    prev_e_ = e;
    filtered_e_ = measured;

#if LINE_FOLLOW_ONLY
    if (race_pace) {
        const int16_t drive = clamp_i16(straight(base_v_ * speed_scale).left, 0, MOTOR_SUM_MAX / 2);
        if (drive == 0) return {0, 0};

        // 中心附近 0/10 mm 单拍跳变会产生 2000 mm/s 的虚假尖峰。进出急弯不裁剪。
        if (near_center) de = clampf(de, -LINE_FOLLOW_CENTER_RATE_MAX, LINE_FOLLOW_CENTER_RATE_MAX);
        race_rate_ += dt / (LINE_FOLLOW_D_FILTER_S + dt) * (de - race_rate_);
        if (centered && same_side_s_ >= LINE_FOLLOW_D_FILTER_S) race_rate_ = 0.0f;
        // 换侧确认只作用于小偏差的 P 项，越过中线时完整保留 D 项制动。
        const float transient = fabsf(e) < LINE_FOLLOW_TIGHT_START_MM
            ? 1.0f - same_side_s_ / LINE_FOLLOW_CONFIRM_S : 0.0f;
        const float p_error = measured * (1.0f - LINE_FOLLOW_TRANSIENT_STEER_REDUCTION * transient);
        const float pd = pd_.step(p_error, race_rate_, LINE_FOLLOW_D_LIMIT);
        const float position = fabsf(measured);
        // 12.5 mm 以后逐渐引入位置补偿，20 mm 以上沿用原急弯曲线。
        const float boost_blend = clampf((position - LINE_FOLLOW_BOOST_START_MM) /
            (LINE_FOLLOW_REVERSE_FULL_MM - LINE_FOLLOW_BOOST_START_MM), 0.0f, 1.0f);
        const float edge = clampf((position - 10.0f) / 17.5f, 0.0f, 1.0f) * boost_blend;
        const float tight = clampf((position - LINE_FOLLOW_TIGHT_START_MM) /
                                   (LINE_FOLLOW_TIGHT_FULL_MM - LINE_FOLLOW_TIGHT_START_MM), 0.0f, 1.0f);
        const float turn_limit = 1.0f + 0.12f * tight;
        const float position_boost = 0.48f * edge + 0.10f * tight * tight;
        const float turn = clampf(pd / STEER_MAX + copysignf(position_boost, measured), -turn_limit, turn_limit);
        const float demand = fmaxf(fabsf(turn) - LINE_FOLLOW_STEER_DEADBAND, 0.0f);
        const float steer = demand + LINE_FOLLOW_STEER_DEADBAND;
        const float bend = clampf((position - 10.0f) / (LINE_FOLLOW_TIGHT_START_MM - 10.0f), 0.0f, 1.0f);
        const float coast_demand = LINE_FOLLOW_COAST_DEMAND -
                                   (LINE_FOLLOW_COAST_DEMAND - LINE_FOLLOW_TIGHT_COAST_DEMAND) * bend;
        // 即使 D 项遇到跳变，15 mm 以内也保留正转。到 17 mm 才允许滑行。
        const float max_drop = 0.75f + 0.25f * clampf((position - LINE_FOLLOW_TIGHT_START_MM) / 2.0f,
                                                     0.0f, 1.0f);
        const float forward_drop = clampf(demand / (coast_demand - LINE_FOLLOW_STEER_DEADBAND),
                                          0.0f, max_drop);
        // 靠近中心沿用原来的减速斜率，在进入内轮零档前平滑收敛。
        const float gentle = forward_drop + 0.30f * forward_drop * (1.0f - forward_drop);
        // 外缘滤波可能仍停在大偏差，用当拍探头位置提前解除反转，并阻止本拍重入。
        const bool returning = same_side && fabsf(e) < LINE_FOLLOW_RETURN_MM &&
            e * race_rate_ < 0.0f && fabsf(race_rate_) >= LINE_FOLLOW_RETURN_MMPS;
        const bool can_reverse = !returning && position > LINE_FOLLOW_REVERSE_START_MM && measured * turn > 0.0f;
        if (!same_side || !can_reverse || steer < LINE_FOLLOW_REVERSE_EXIT) {
            reverse_confirm_s_ = 0.0f;
            inner_reversing_ = false;
        }
        if (!inner_reversing_) {
            if (can_reverse && steer >= LINE_FOLLOW_REVERSE_ENTER) {
                reverse_confirm_s_ += dt;
                const bool sharp_entry = position >= 25.0f || (!same_side && position >= LINE_FOLLOW_REVERSE_FULL_MM);
                inner_reversing_ = sharp_entry || reverse_confirm_s_ >= LINE_FOLLOW_REVERSE_CONFIRM_S;
            } else {
                reverse_confirm_s_ = 0.0f;
            }
        }
        // 19～20 mm 渐开反转，20 mm 恢复原有反转幅度。
        const float reverse_blend = clampf((position - LINE_FOLLOW_REVERSE_START_MM) /
            (LINE_FOLLOW_REVERSE_FULL_MM - LINE_FOLLOW_REVERSE_START_MM), 0.0f, 1.0f);
        const float reverse_demand = steer - coast_demand;
        const float reverse = inner_reversing_
            ? 0.90f * clampf(reverse_demand / LINE_FOLLOW_REVERSE_KNEE, 0.0f, 1.0f)
            + 0.10f * clampf((reverse_demand - LINE_FOLLOW_REVERSE_KNEE) / LINE_FOLLOW_REVERSE_TAIL,
                             0.0f, 1.0f) : 0.0f;

        // 先收内轮，确认反转后再给外轮增扭。满偏默认 +420/-340，均值 +40‰。
        const float outside_request = drive * (1.0f + 0.12f * gentle + 0.115f * tight * reverse * reverse_blend);
        const float outside = outside_request - bend * fmaxf(outside_request - LINE_FOLLOW_OUTSIDE_CAP, 0.0f);
        const int16_t outside_pwm = clamp_i16(lroundf(outside), 0, MOTOR_MAX_PWM);
        const float inside_ratio = 1.0f - gentle - reverse;
        const float inside = fabsf(inside_ratio) <= 0.025f ? 0.0f : drive * inside_ratio;
        const float min_sum = fminf(0.50f * drive, 80.0f);
        const int16_t min_inside = static_cast<int16_t>(lroundf(min_sum)) - outside_pwm;
        int16_t limited_inside = clamp_i16(lroundf(inside), min_inside, MOTOR_MAX_PWM);
        if (limited_inside < 0) limited_inside = static_cast<int16_t>(lroundf(limited_inside * reverse_blend));
        return turn >= 0.0f ? Cmd{outside_pwm, limited_inside} : Cmd{limited_inside, outside_pwm};
    }
#endif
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
#if USE_ULTRASONIC
        // 直道按驱动的总 PWM 预算预留余量。
        const int16_t drive = clamp_i16(cruise, 0, MOTOR_SUM_MAX / 2);
        constexpr float deadband = TURN_DEADBAND_DEMAND;
        if (demand <= deadband) return {drive, drive};

        const float gentle = clampf((demand - deadband) / (TURN_SHARP_DEMAND - deadband), 0.0f, 1.0f);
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
    if (LINE_FOLLOW_PROFILE) {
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
    if (LINE_FOLLOW_PROFILE && error_mm >= LINE_FOLLOW_TURN_BLEND_MM && e * u > 0.0f) {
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
