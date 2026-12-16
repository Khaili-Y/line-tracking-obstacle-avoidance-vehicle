#include "app/avoider.h"
#include "algo/pid.h"

#if USE_ULTRASONIC
#if LINE_FORWARD
namespace {
constexpr float EXTRA_DEPART_MS = 250.0f;
constexpr unsigned CENTER_CONFIRM_FRAMES = 4;  // 连续 20 ms
// 直装超声转向后即可能失去回波。各段独立计时，不能用无回波推断车尾已过障。
constexpr float TURN_MIN_MS = 400.0f;
constexpr float DIAGONAL_MIN_MS = 260.0f;
constexpr float PASS_MIN_MS = US_FORWARD_PASS_MS;
constexpr float BEND_PASS_MIN_MS = 600.0f;
constexpr float BEND_SEEK_MS = 2100.0f;
constexpr float BEND_TURN_IN_MS = 390.0f;
}
#endif

void Avoider::cancel() {
    phase_ = PH_NONE;
    side_ = 0;
    elapsed_ms_ = seek_ms_ = 0;
    white_ms_ = 0;
    saw_edge_ = false;
    started_centered_ = false;
    started_off_line_ = false;
    turn_scale_ = pass_scale_ = 1;
    retry_ = false;
    resetRecoveryConfirmation();
}

void Avoider::trigger(int8_t obstacle_side, const LineInfo& line, bool returning_bend, bool close_entry) {
    cancel();
    side_ = obstacle_side > 0 ? 1 : -1;
    started_centered_ = line.narrow && fabsf(line.pos_mm) <= 0.5f * GRAY_PITCH_MM;
    started_off_line_ = LINE_FORWARD && line.lost;
#if LINE_FORWARD
    entry_position_mm_ = line.narrow ? line.pos_mm * side_ : 0.0f;
    returning_bend_ = returning_bend;
    close_entry_ = close_entry;
    bend_timed_ = false;
    extra_pass_ms_ = 0;
#else
    (void)returning_bend;
    (void)close_entry;
#endif
    saw_edge_ = line.narrow && line.pos_mm * side_ >= US_EDGE_MM;
    phase_ = PH_OUT;
}

void Avoider::resetRecoveryConfirmation() {
    frames_ = 0;
#if LINE_FORWARD
    centered_frames_ = 0;
    clear_path_ms_ = 0;
#endif
    candidate_ = false;
    clear_exit_ms_ = 0;
}

const char* Avoider::phaseName() const {
    switch (phase_) {
        case PH_OUT:   return "OUT";
        case PH_DIAGONAL: return "DIAGONAL";
        case PH_ALIGN: return "ALIGN";
        case PH_PASS:  return "PASS";
        case PH_SEEK:
#if LINE_FORWARD
            if (returning_bend_ && !candidate_ && !retry_) return "BEND_SEEK";
#endif
            return candidate_ ? "CATCH" : (retry_ ? "RETRY" : "SEEK");
        case PH_TIMEOUT:return "AVOID_TIMEOUT";
        case PH_NO_SHIFT:return "NO_SHIFT";
        default: return "TRACK";
    }
}

int Avoider::steer() const {
    if (phase_ == PH_OUT) return -side_ * US_TURN_DIFF;
    if (phase_ == PH_ALIGN) return side_ * US_TURN_DIFF;
    if (phase_ == PH_SEEK) {
        int strength = candidate_ ? params.search / 3 : params.search;
#if LINE_FORWARD
        // 回弯方向已知时，先收紧弧线，再放缓。只要扫到候选线就立即减小差速。
        if (returning_bend_ && !retry_ && !candidate_) {
            // 等回波多走了一段时，适当延长回拐，再收小后半段的差速。
            const float gain = (seek_ms_ < BEND_TURN_IN_MS + 0.4f * extra_pass_ms_
                                ? 240.0f : 65.0f - 0.10f * extra_pass_ms_) / 35.0f;
            strength = lroundf(fminf(250.0f, params.search * gain));
        }
#endif
        return (retry_ ? -side_ : side_) * strength;
    }
    return 0;
}

void Avoider::update(const LineInfo& line, float dt, bool sonar_clear) {
    if (!active() || timedOut()) return;
    const float ms = dt * 1000.0f;
    elapsed_ms_ += ms;
#if LINE_FORWARD
    clear_path_ms_ = sonar_clear ? clear_path_ms_ + ms : 0;
#endif
    if (phase_ == PH_OUT) {
        // 右障左让时黑线应先向右移动。全白本身不能证明已成功让位。
        if (line.narrow) saw_edge_ = line.pos_mm * side_ >= US_EDGE_MM;
        white_ms_ = line.lost && saw_edge_ ? white_ms_ + ms : 0;
        // 接管时已全白就没有起始线位。只有转出动作完成且双超声持续清空
        // 一个刷新窗口，才能在仍未见线时继续。近障、测距暂停和回线均清零。
        clear_exit_ms_ = started_off_line_ && line.lost && sonar_clear ? clear_exit_ms_ + ms : 0;
#if LINE_FORWARD
        // 反向弯先等灰度确认已从正确的一侧离线。起绕时距外缘越近，
        // 观测到的离线用时就越短，因此按初始偏差补偿。慢响应多给一点让位余量。
        if (returning_bend_ && white_ms_ >= US_DEPART_MS && !bend_timed_) {
            const float exit_ms = elapsed_ms_ - white_ms_ + ms;
            const float delay = clampf((exit_ms + 2.0f * entry_position_mm_ - 215.0f) / 90.0f, 0.0f, 1.0f);
            turn_scale_ = (380.0f + 65.0f * delay) / 600.0f;
            bend_timed_ = true;
            started_centered_ = false;
        }
#endif
        // 普通绕行只在居中起绕时估计响应快慢。模型的居中至全白时间约 220–320 ms。
        if (started_centered_ && white_ms_ >= US_DEPART_MS) {
            const float exit_ms = elapsed_ms_ - white_ms_ + ms;
            const float response = clampf((exit_ms - 220.0f) / 100.0f, 0.0f, 1.0f);
            turn_scale_ = (380.0f + 200.0f * response) / 600.0f;
            pass_scale_ = (1200.0f + 1000.0f * response) / 2200.0f;
            started_centered_ = false;
        }
        const float out_ms = params.t1 * turn_scale_;
#if LINE_FORWARD
        if (elapsed_ms_ < TURN_MIN_MS) return;
#endif
        if (elapsed_ms_ < out_ms) return;
        if (white_ms_ < US_DEPART_MS && clear_exit_ms_ < US_STALE_US / 1000.0f
#if LINE_FORWARD
            && clear_path_ms_ < US_STALE_US / 1000.0f
#endif
        ) {
#if LINE_FORWARD
            // 弯中转出时，黑线可能刚从另一侧移到障碍侧。只给正在让位
            // 或已进入离线确认的动作补时间，始终居中、反向和静止不放行。
            const float offset = line.pos_mm * side_;
            const bool moving_out = line.narrow && offset >= 1.5f * GRAY_PITCH_MM &&
                                    offset - entry_position_mm_ >= GRAY_PITCH_MM;
            if (elapsed_ms_ < out_ms + EXTRA_DEPART_MS && (moving_out || white_ms_ > 0)) return;
#endif
            phase_ = PH_NO_SHIFT;
            return;
        }
        // 额外转出的时间不能从后续斜行、回正中扣掉。
        elapsed_ms_ = LINE_FORWARD ? 0 : elapsed_ms_ - out_ms;
        phase_ = PH_DIAGONAL;
    }
    if (phase_ == PH_DIAGONAL) {
        // 先沿让位后的航向多走一小段，车身获得侧向余量后再反打回正。
#if LINE_FORWARD
        if (elapsed_ms_ < fmaxf(DIAGONAL_MIN_MS, params.gap)) return;
        elapsed_ms_ = 0;
#else
        if (elapsed_ms_ < params.gap * turn_scale_) return;
        elapsed_ms_ -= params.gap * turn_scale_;
#endif
        phase_ = PH_ALIGN;
        return;
    }
#if LINE_FORWARD
    if (phase_ == PH_SEEK && sonar_clear && line.narrow && fabsf(line.pos_mm) <= 1.5f * GRAY_PITCH_MM) {
        if (centered_frames_ && fabsf(line.pos_mm - previous_center_mm_) > GRAY_PITCH_MM)
            centered_frames_ = 0;
        previous_center_mm_ = line.pos_mm;
        if (++centered_frames_ >= CENTER_CONFIRM_FRAMES) {
            phase_ = PH_NONE;
            return;
        }
    } else {
        centered_frames_ = 0;
    }
#endif
    if (phase_ == PH_ALIGN) {
#if LINE_FORWARD
        // 连续弯需要顺着下一个弯多转；已朝让位侧偏转时保留一部分横向速度。
        const float trim_ms = returning_bend_ ? 340.0f :
            (entry_position_mm_ <= -GRAY_PITCH_MM ? -80.0f : 60.0f);
        if (elapsed_ms_ < fmaxf(TURN_MIN_MS, params.t2 * turn_scale_ + trim_ms)) return;
        elapsed_ms_ = 0;
#else
        if (elapsed_ms_ < params.t2 * turn_scale_) return;
        elapsed_ms_ -= params.t2 * turn_scale_;
#endif
        phase_ = PH_PASS;
    }
    if (phase_ == PH_PASS) {
#if LINE_FORWARD
        // 回正结束的这一拍也算通过。单组 1～3 路窄线直接交回 PD，
        // 不等超声清空或直行计时结束。宽横线和分离黑点不触发接管。
        if (line.narrow) {
            phase_ = PH_NONE;
            return;
        }
        const bool clear = clear_path_ms_ >= US_STALE_US / 1000.0f;
        const float pass_ms = returning_bend_ && clear && line.lost
            ? BEND_PASS_MIN_MS : fmaxf(PASS_MIN_MS, params.t3);
        if (elapsed_ms_ < pass_ms) return;
#else
        const float pass_ms = params.t3 * pass_scale_;
        if (elapsed_ms_ < pass_ms) {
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
#endif
#if LINE_FORWARD
        // 等到空旷再提前回拐。此前等待的时间不能从搜线预算中扣掉。
        returning_bend_ = returning_bend_ && clear && line.lost;
        extra_pass_ms_ = clampf(elapsed_ms_ - BEND_PASS_MIN_MS, 0.0f, 300.0f);
        elapsed_ms_ = 0;
#else
        elapsed_ms_ -= pass_ms;
#endif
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
    float seek_limit = US_SEEK_MS;
#if LINE_FORWARD
    if (returning_bend_) seek_limit = BEND_SEEK_MS;
#endif
    if (seek_ms_ >= (retry_ ? US_RETRY_MS : seek_limit) && !frames_) {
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
