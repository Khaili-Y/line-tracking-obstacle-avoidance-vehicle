#include "app/avoider.h"
#include "algo/pid.h"

#if USE_ULTRASONIC
void Avoider::cancel() {
    phase_ = PH_NONE;
    side_ = 0;
    elapsed_ms_ = seek_ms_ = 0;
    white_ms_ = 0;
    saw_edge_ = false;
    started_centered_ = false;
    turn_scale_ = pass_scale_ = 1;
    retry_ = false;
    resetRecoveryConfirmation();
}

void Avoider::trigger(int8_t obstacle_side, const LineInfo& line) {
    cancel();
    side_ = obstacle_side > 0 ? 1 : -1;
    started_centered_ = line.narrow && fabsf(line.pos_mm) <= 0.5f * GRAY_PITCH_MM;
    saw_edge_ = line.narrow && line.pos_mm * side_ >= US_EDGE_MM;
    phase_ = PH_OUT;
}

void Avoider::resetRecoveryConfirmation() {
    frames_ = 0;
    candidate_ = false;
}

const char* Avoider::phaseName() const {
    switch (phase_) {
        case PH_OUT:   return "OUT";
        case PH_DIAGONAL: return "DIAGONAL";
        case PH_ALIGN: return "ALIGN";
        case PH_PASS:  return "PASS";
        case PH_SEEK:  return candidate_ ? "CATCH" : (retry_ ? "RETRY" : "SEEK");
        case PH_TIMEOUT:return "AVOID_TIMEOUT";
        case PH_NO_SHIFT:return "NO_SHIFT";
        default: return "TRACK";
    }
}

int Avoider::steer() const {
    if (phase_ == PH_OUT) return -side_ * (US_OUTER_PWM / 2);
    if (phase_ == PH_ALIGN) return side_ * (US_OUTER_PWM / 2);
    if (phase_ == PH_SEEK) {
        const int strength = candidate_ ? params.search / 3 : params.search;
        return (retry_ ? -side_ : side_) * strength;
    }
    return 0;
}

void Avoider::update(const LineInfo& line, float dt) {
    if (!active() || timedOut()) return;
    const float ms = dt * 1000.0f;
    elapsed_ms_ += ms;
    if (phase_ == PH_OUT) {
        // 右障左让时黑线应先向右移动。全白本身不能证明已成功让位。
        if (line.narrow) saw_edge_ = line.pos_mm * side_ >= US_EDGE_MM;
        white_ms_ = line.lost && saw_edge_ ? white_ms_ + ms : 0;
        // 只在居中起绕时估计响应快慢，以免把原本就在外缘的弯线当成快速横移。
        // 主机模型的居中至全白时间约 220–320 ms。仅缩短时间，不延长用户设的上限。
        if (started_centered_ && white_ms_ >= US_DEPART_MS) {
            const float exit_ms = elapsed_ms_ - white_ms_ + ms;
            const float response = clampf((exit_ms - 220.0f) / 100.0f, 0.0f, 1.0f);
            turn_scale_ = (380.0f + 200.0f * response) / 600.0f;
            pass_scale_ = (1200.0f + 1000.0f * response) / 2200.0f;
            started_centered_ = false;
        }
        if (elapsed_ms_ < params.t1 * turn_scale_) return;
        if (white_ms_ < US_DEPART_MS) {
            phase_ = PH_NO_SHIFT;
            return;
        }
        elapsed_ms_ -= params.t1 * turn_scale_;
        phase_ = PH_DIAGONAL;
    }
    if (phase_ == PH_DIAGONAL) {
        // 先沿让位后的航向多走一小段，车身获得侧向余量后再反打回正。
        if (elapsed_ms_ < params.gap * turn_scale_) return;
        elapsed_ms_ -= params.gap * turn_scale_;
        phase_ = PH_ALIGN;
        return;
    }
    if (phase_ == PH_ALIGN) {
        if (elapsed_ms_ < params.t2 * turn_scale_) return;
        elapsed_ms_ -= params.t2 * turn_scale_;
        phase_ = PH_PASS;
    }
    if (phase_ == PH_PASS) {
        // 通过时主线可能随弯道提前返回。连续窄线可提前接管，单帧黑点不缩短通过时间。
        if (elapsed_ms_ < params.t3 * pass_scale_) {
            const bool near_previous = !frames_ || fabsf(line.pos_mm - last_mm_) <= GRAY_PITCH_MM;
            if (!line.narrow || line.active < 2 || !near_previous) {
                frames_ = 0;
                return;
            }
            last_mm_ = line.pos_mm;
            if (++frames_ < AVOID_RECOVER_CONFIRM_FRAMES) return;
            phase_ = PH_NONE;
            return;
        }
        elapsed_ms_ -= params.t3 * pass_scale_;
        phase_ = PH_SEEK;
    }

    // 反复出现短暂候选时也要限制搜索总时长。
    if (elapsed_ms_ >= US_RECOVER_LIMIT_MS) {
        phase_ = PH_TIMEOUT;
        return;
    }
    const bool continuous = !frames_ || fabsf(line.pos_mm - last_mm_) <= GRAY_PITCH_MM;
    const bool narrow = line.narrow && line.active >= 2 && continuous;
    // 第一轮应从障碍侧见线；反扫时允许从任意一侧重新捕获。
    const bool expected = retry_ || frames_ || line.pos_mm * side_ >= -0.5f * GRAY_PITCH_MM;
    candidate_ = expected && line.narrow && continuous;
    if (narrow && expected) {
        last_mm_ = line.pos_mm;
        if (++frames_ >= AVOID_RECOVER_CONFIRM_FRAMES) {
            phase_ = PH_NONE;
            return;
        }
    } else {
        frames_ = 0;  // 单探头只减小差速，不足以确认主线。
    }
    seek_ms_ += ms;
    if (seek_ms_ >= (retry_ ? US_RETRY_MS : US_SEEK_MS) && !frames_) {
        if (retry_) phase_ = PH_TIMEOUT;
        else {
            retry_ = true;
            seek_ms_ = 0;
            candidate_ = false;
        }
    }
}
#else
static float moveToward(float cur, float target, float max_step) {
    float d = target - cur;
    if (d >  max_step) d =  max_step;
    if (d < -max_step) d = -max_step;
    return cur + d;
}

void Avoider::trigger(int8_t obstacle_side) {
    side_    = (obstacle_side >= 0) ? 1 : -1;
    phase_   = PH_SHIFT;
    t_       = 0.0f;
    t_total_ = 0.0f;
    offset_  = 0.0f;
    resetRecoveryConfirmation();
}

void Avoider::cancel() {
    phase_  = PH_NONE;
    offset_ = 0.0f;
    t_ = t_total_ = 0.0f;
    resetRecoveryConfirmation();
}

float Avoider::speedScale() const {
    switch (phase_) {
        case PH_SHIFT:   return 0.75f;
        case PH_BLIND:   return 0.65f;
        case PH_RECOVER: return 0.55f;
        default:         return 1.00f;
    }
}

void Avoider::update(const LineInfo& line, float dt) {
    if (!active() || timedOut()) return;

    float dtms = dt * 1000.0f;
    t_       += dtms;
    t_total_ += dtms;

    if (t_total_ > AVOID_TIMEOUT_MS) {
        phase_ = PH_TIMEOUT;
        return;
    }

    /* 让位方向与障碍侧相反：障碍在右(+1) → offset 取正 → 车向左 */
    float target = (float)side_ * shift_mm_;

    switch (phase_) {
        case PH_SHIFT:
            offset_ = moveToward(offset_, target, AVOID_SHIFT_RATE * dt);

            /* 线跑出视场后进入直行通过阶段。单侧红外可能在并排时解除触发。 */
            if (line.lost) {
                phase_ = PH_BLIND;
                t_ = 0.0f;
            }
            break;

        case PH_BLIND:
            /* 偏移保持不动，直行通过；时长按障碍物深度标定（config.h ★T12）。
             * 这里刻意不用红外提前结束盲走：车与障碍物并排时，前向红外的
             * 35° 视锥已经照不到侧面的障碍，读数会跳回"无目标"，据此退出会
             * 导致车尾还在障碍旁边就回拉。时间开环比错误信号更可靠。 */
            if (t_ > (float)AVOID_BLIND_MS) {
                phase_ = PH_RECOVER;
                t_ = 0.0f;
            }
            break;

        case PH_RECOVER: {
            // 20 mm 主线在本车的探头间距下通常只压同一组 2–3 路。
            const uint8_t groups = line.black_mask & ~(line.black_mask << 1);
            const bool narrow_line = !line.lost && line.active >= 2 && line.active <= 3 &&
                                     __builtin_popcount(groups) == 1;
            const bool wrong_side = recovery_frames_ == 0 &&
                                    line.pos_mm * side_ < -0.5f * GRAY_PITCH_MM;
            const bool position_jumped = recovery_frames_ > 0 &&
                                         fabsf(line.pos_mm - recovery_pos_mm_) > GRAY_PITCH_MM;
            if (!narrow_line || wrong_side || position_jumped) {
                resetRecoveryConfirmation();
                break;
            }

            recovery_pos_mm_ = line.pos_mm;
            if (searchingForLine()) {
                ++recovery_frames_;
                if (searchingForLine()) break;
                offset_ = line.pos_mm;  // 确认后从当前线位开始逐步回正。
            }

            offset_ = moveToward(offset_, 0.0f, AVOID_SHIFT_RATE * dt);
            if (fabsf(offset_) < 6.0f && fabsf(line.pos_mm) <= GRAY_PITCH_MM) {
                offset_ = 0.0f;
                phase_ = PH_NONE;
            }
            break;
        }

        default:
            break;
    }
}
#endif
