#include "app/avoider.h"
#include "algo/pid.h"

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
