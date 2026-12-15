#include "app/avoider.h"
#include "algo/pid.h"

#if USE_ULTRASONIC
void Avoider::cancel() {
    phase_ = PH_NONE;
    side_ = 0;
    elapsed_ms_ = seek_ms_ = 0;
    retry_ = false;
    resetRecoveryConfirmation();
}

void Avoider::trigger(int8_t obstacle_side) {
    cancel();
    side_ = obstacle_side > 0 ? 1 : -1;
    phase_ = PH_BRAKE;
}

void Avoider::resetRecoveryConfirmation() {
    if (waitingClear()) elapsed_ms_ = 0;
    frames_ = 0;
    candidate_ = false;
}

const char* Avoider::phaseName() const {
    switch (phase_) {
        case PH_BRAKE: return "BRAKE";
        case PH_PIVOT: return "PIVOT";
        case PH_CLEAR: return "PIVOT_WAIT";
        case PH_DIAGONAL: return "DIAGONAL";
        case PH_ALIGN: return "ALIGN";
        case PH_PASS:  return "PASS";
        case PH_SEEK:  return candidate_ ? "CATCH" : (retry_ ? "RETRY" : "SEEK");
        case PH_TIMEOUT:return "AVOID_TIMEOUT";
        default: return "TRACK";
    }
}

int Avoider::steer() const {
    if (phase_ == PH_PIVOT) return -side_ * US_PIVOT_PWM;
    if (phase_ == PH_ALIGN) return side_ * US_PIVOT_PWM;
    if (phase_ == PH_SEEK) {
        // 先快速转向主线，再保持斜向接近，避免持续大差速兜圈。见线立即收小差速。
        const bool gentle = candidate_ || (!retry_ && seek_ms_ >= US_SEEK_TURN_MS);
        const int strength = gentle ? params.search / 6 : params.search;
        return (retry_ ? -side_ : side_) * strength;
    }
    return 0;
}

void Avoider::update(const LineInfo& line, float dt, bool front_clear) {
    if (!active() || timedOut()) return;
    const float ms = dt * 1000.0f;
    elapsed_ms_ += ms;
    // 每次切换从实际发出本段指令起计时。制动和等回波的时间不挤占转向。
    const Phase previous = phase_;
    switch (phase_) {
        case PH_BRAKE:
            if (elapsed_ms_ < US_BRAKE_MS) return;
            phase_ = PH_PIVOT;
            break;
        case PH_PIVOT:
            if (elapsed_ms_ < params.t1) return;
            phase_ = PH_CLEAR;
            break;
        case PH_CLEAR:
            // 两个探头各有一次刷新机会。单次空回波不能直接放行。
            if (!front_clear) elapsed_ms_ = 0;
            if (elapsed_ms_ < US_CLEAR_MS) return;
            phase_ = PH_DIAGONAL;
            break;
        case PH_DIAGONAL:
            if (elapsed_ms_ < params.gap) return;
            phase_ = PH_ALIGN;
            break;
        case PH_ALIGN:
            if (elapsed_ms_ < US_CHANGE_MS + params.t2) return;
            phase_ = PH_PASS;
            break;
        case PH_PASS:
            // 原地转动、斜行、通过时看到的黑线可能还是起绕处的线。
            if (elapsed_ms_ < US_CHANGE_MS + params.t3) return;
            phase_ = PH_SEEK;
            break;
        default: break;
    }
    if (phase_ != previous) {
        elapsed_ms_ = 0;
        if (phase_ != PH_SEEK) return;
    }

    // 反复出现短暂候选时也要限制搜索总时长。
    if (elapsed_ms_ >= US_RECOVER_LIMIT_MS) {
        phase_ = PH_TIMEOUT;
        return;
    }
    const bool continuous = !frames_ || fabsf(line.pos_mm - last_mm_) <= GRAY_PITCH_MM;
    const bool narrow = line.narrow && line.active >= 2 && continuous;
    // 已走完通过段，弯道主线可能已越过车头中心。两侧都要求连续窄线。
    candidate_ = line.narrow && continuous;
    if (narrow) {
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
