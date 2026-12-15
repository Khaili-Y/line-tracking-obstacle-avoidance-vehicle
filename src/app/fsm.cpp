#include "app/fsm.h"
#include "algo/pid.h"

namespace {
constexpr float LINE_FOLLOW_LOST_EDGE_MM = 25.0f;
constexpr float LINE_FOLLOW_LOST_PIVOT_MS = 180.0f;
constexpr float LINE_FOLLOW_UNCERTAIN_SLOW_MS = 80.0f;
constexpr float LINE_FOLLOW_UNCERTAIN_STOP_MS = 220.0f;
constexpr float LINE_FOLLOW_WIDE_GRACE_MS = 450.0f;
constexpr float LINE_FOLLOW_WIDE_SPEED_SCALE = 0.82f;
constexpr uint8_t LINE_FOLLOW_JUMP_CONFIRM_FRAMES = 3;
constexpr float LOST_SWEEP_STEP_MM = 1.5f * GRAY_PITCH_MM;
}

void Fsm::begin() {
    trk_.setGains(KP_DEFAULT, KD_DEFAULT);
    trk_.setBaseSpeed(V_BASE_DEFAULT);
    trk_.reset();
    avo_.cancel();
    boot_ms_ = millis();
    st_ = ST_ARM;
    race_center_ms_ = 0.0f;
    finish_arm_narrow_ms_ = 0.0f;
    finish_sweep_after_ms_ = 0.0f;
    finish_full_cnt_ = 0;
    uncertain_ms_ = 0.0f;
    track_limited_ = false;
    pending_pos_frames_ = 0;
}

void Fsm::reset() {
    begin();
    run_ms_ = 0.0f;
    start_ms_ = clear_ms_ = start_obstacle_ms_ = 0.0f;
    resetStripe();
    lost_ms_ = lost_search_ms_ = avoid_cd_ms_ = 0.0f;
    last_pos_ = 0.0f;
    obst_cnt_  = 0;
    both_cnt_  = 0;
    obstacle_armed_ = true;
#if USE_ULTRASONIC
    sonar_hold_ = false;
    sonar_check_ = false;
    approach_side_ = 0;
    bend_guard_ms_ = 0;
    sonar_clear_ms_ = 0;
#endif
}

const char* Fsm::stateName() const {
#if USE_ULTRASONIC
    if (sonar_hold_ && !finished()) return "SONAR_HOLD";
    if (st_ == ST_AVOID) return avo_.phaseName();
    if (st_ == ST_TRACK && sonar_check_) return track_limited_ ? "CHECK_SLOW" : "CHECK";
    if (st_ == ST_TRACK && track_limited_) return "SLOW";
#endif
    switch (st_) {
        case ST_ARM:    return "ARM";
        case ST_START:  return "START";
        case ST_START_CLEAR: return "START_CLEAR";
        case ST_TRACK:  return "TRACK";
        case ST_AVOID:  return "AVOID";
        case ST_LOST:   return "LOST";
        case ST_WAIT_LINE: return "WAIT_LINE";
        case ST_FINISH: return avo_.timedOut() ? "AVOID_TIMEOUT" : "FINISH";
        case ST_START_TIMEOUT: return "START_TIMEOUT";
        default:        return "?";
    }
}

void Fsm::resetStripe() {
    sweep_ms_ = 0.0f;
    sweep_mask_ = 0;
    stripe_wide_cnt_ = 0;
    stripe_split_seen_ = false;
    black_cnt_ = 0;
}

bool Fsm::stripeDetected(const LineInfo& line, float dtms, uint8_t entry_active) {
    if (line.lost || line.active == 0) {
        resetStripe();
        return false;
    }

    const bool finish = LINE_FOLLOW_PROFILE && entry_active > 1;
    const float window = finish ? LINE_FOLLOW_FINISH_SWEEP_MS : STRIPE_SWEEP_MS;
    if (sweep_ms_ >= window) resetStripe();
    const float sweep_scale = finish ? 1.0f : clampf(trk_.baseSpeed() / V_BASE_DEFAULT, 0.1f, 1.0f);

    if (entry_active > 1) {
        const bool confirmed = stripe_wide_cnt_ >= ALLBLACK_HOLD && stripe_split_seen_;
        if (!confirmed && line.active < entry_active) {
            resetStripe();
            return false;
        }

        if (line.active >= entry_active) {
            if (stripe_wide_cnt_ < ALLBLACK_HOLD) ++stripe_wide_cnt_;

            // 主线与斜横线在交点两侧形成分离的黑区；普通单条弯线仍是连续黑区。
            const uint8_t groups = line.black_mask & ~(line.black_mask << 1);
            if (__builtin_popcount(groups) >= 2) stripe_split_seen_ = true;
        }
    }

    // 确认横线特征后，允许中间只有 1–3 路压黑，继续保留此前的扫线记录。
    sweep_ms_ += dtms * sweep_scale;
    sweep_mask_ |= line.black_mask;
    const bool sweep_confirmed = entry_active == 1 ||
        (stripe_wide_cnt_ >= ALLBLACK_HOLD && stripe_split_seen_);
    const bool stripe = (!finish && line.all_black) ||
        (sweep_confirmed && __builtin_popcount(sweep_mask_) >= FINISH_BLACK_N);
    // 保留高速斜撞的三帧宽线捷径（例如 5、8、8 路）。循迹档还要求扫到
    // 分离黑区或覆盖整排，且最后两帧均达到六路。回线冷却期间不走这条路径。
    const bool spans_bar = __builtin_popcount(sweep_mask_) == GRAY_N;
    if (finish && stripe_wide_cnt_ >= ALLBLACK_HOLD && (stripe_split_seen_ || spans_bar) &&
        finish_full_cnt_ >= ALLBLACK_HOLD - 1) return true;
    if (!finish && entry_active > 1 && stripe_wide_cnt_ >= ALLBLACK_HOLD &&
        line.all_black && black_cnt_ >= ALLBLACK_HOLD - 2) return true;
    if (!stripe) black_cnt_ = 0;
    else if (black_cnt_ < ALLBLACK_HOLD) ++black_cnt_;
    return black_cnt_ >= ALLBLACK_HOLD;
}

Fsm::Cmd Fsm::updateStart(const LineInfo& line, float dt) {
    const float dtms = dt * 1000.0f;
    start_ms_ += dtms;
    const float base = trk_.baseSpeed();
    const float speed = clampf(base, 0.0f, START_V_MAX);

    if (st_ == ST_START) {
        if (start_ms_ >= START_FIND_MS) {
#if USE_ULTRASONIC
            return recoverLine(line);
#else
            st_ = ST_START_TIMEOUT;
            return {0, 0};
#endif
        }

        if (stripeDetected(line, dtms, 1)) {
            st_ = ST_START_CLEAR;
            start_ms_ = 0.0f;
            resetStripe();
        }
        return trk_.straight(speed);
    }

    run_ms_ += dtms;
    lost_ms_ = line.lost ? lost_ms_ + dtms : 0.0f;
    const float timeout_ms = LINE_FOLLOW_PROFILE ? LINE_FOLLOW_START_RETRY_MS : START_CLEAR_TIMEOUT_MS;
    if (start_ms_ >= timeout_ms || (!LINE_FOLLOW_PROFILE && lost_ms_ >= START_GAP_MS)) {
#if USE_ULTRASONIC
        return recoverLine(line);
#else
        st_ = ST_START_TIMEOUT;
        return {0, 0};
#endif
    }

    const bool leaving_stripe = clear_ms_ < START_STRAIGHT_EXIT_MS;
    const bool confirm_narrow = LINE_FOLLOW_PROFILE ? line.active <= 3 : line.narrow;
    if (line.all_black || line.lost || (leaving_stripe && !confirm_narrow)) {
        // 纯循迹斜出带时，偶发白帧或主线旁的四路宽黑不应抹掉全部进度。
        // 每个干扰帧扣两倍时间，连续 50 ms 即清空。重新压上起步带则立即清空。
        const bool transient = LINE_FOLLOW_PROFILE && clear_ms_ > 0.0f &&
            (line.lost || lineIsSlightlyWide(line, last_pos_, GRAY_PITCH_MM));
        clear_ms_ = transient ? fmaxf(0.0f, clear_ms_ - 2.0f * dtms) : 0.0f;
        trk_.reset();
        if (line.all_black) last_pos_ = 0.0f;
        if (!LINE_FOLLOW_PROFILE && line.lost && last_pos_ != 0.0f &&
            lost_ms_ < RACE_KEEP_TURN_MS) return raceRecoverTurn();
        return trk_.straight(LINE_FOLLOW_PROFILE && !line.lost ? base : speed);
    }

    if (leaving_stripe) {
        clear_ms_ += dtms * speed / START_V_MAX;
        // 一看到窄线就转向，确认离开起步带后进入 TRACK。
        if (LINE_FOLLOW_PROFILE && clear_ms_ >= START_STRAIGHT_EXIT_MS) st_ = ST_TRACK;
    }

    if (confirm_narrow) last_pos_ = line.pos_mm;
    const Cmd cmd = trackLine(line.pos_mm, dt);
    if (LINE_FOLLOW_PROFILE || leaving_stripe) return cmd;

    // 按实际发出的前进命令折算。低速设置和转弯降速都延长过线余量。
    const float avg_pwm = 0.5f * (cmd.left + cmd.right);
    clear_ms_ += dtms * fmaxf(avg_pwm, 0.0f) / START_CLEAR_REF_PWM;
    if (clear_ms_ >= START_CLEAR_MS) st_ = ST_TRACK;
    return cmd;
}

Fsm::Cmd Fsm::trackLine(float pos_mm, float dt, float speed_scale) {
#if USE_ULTRASONIC
    // 回线后由共用循迹处理单路、短白缝和真丢线，最初 180 ms 只限制速度。
    if (st_ == ST_TRACK && avoid_cd_ms_ > AVOID_COOLDOWN_MS - US_SETTLE_MS &&
        trk_.baseSpeed() > V_AVOID) {
        speed_scale = fminf(speed_scale, V_AVOID / trk_.baseSpeed());
    }
#endif
    // 只有 esp32dev 的 35% → 70% 需要居中解锁，纯循迹从第一帧窄线就用设定基准。
    if (!LINE_FOLLOW_PROFILE && race_center_ms_ < RACE_ACCEL_CENTER_MS && trk_.baseSpeed() > START_V_MAX) {
        speed_scale *= START_V_MAX / trk_.baseSpeed();
    }
    const Cmd cmd = trk_.step(pos_mm, 0.0f, speed_scale, dt, true);
#if USE_ULTRASONIC
    // 限制最终差速，覆盖边缘压线、短白缝和 D 项反向修正。背离障碍仍可转。
    if (st_ == ST_TRACK && approach_side_ * (cmd.left - cmd.right) > 0) {
        track_limited_ = true;
        return trk_.straight(fminf(trk_.baseSpeed(), US_APPROACH_SPEED));
    }
#endif
    return cmd;
}

bool Fsm::acceptTrackPosition(const LineInfo& line, float& pos_mm) {
    if (!lineTrackingPosition(line, last_pos_, GRAY_PITCH_MM, GRAY_REVERSED != 0, pos_mm)) {
        pending_pos_frames_ = 0;
        return false;
    }
    if (fabsf(pos_mm - last_pos_) <= 1.5f * GRAY_PITCH_MM) {
        pending_pos_frames_ = 0;
        return true;
    }

    // 远处的孤立跳变需要连续确认，避免阴影把线位瞬间拉到另一侧。
    if (pending_pos_frames_ == 0 || fabsf(pos_mm - pending_pos_) > 0.5f * GRAY_PITCH_MM) {
        pending_pos_ = pos_mm;
        pending_pos_frames_ = 1;
        return false;
    }
    if (++pending_pos_frames_ < LINE_FOLLOW_JUMP_CONFIRM_FRAMES) return false;
    pending_pos_frames_ = 0;
    return true;
}

#if USE_ULTRASONIC
// 绕行或起步未完成时，退出定时动作，用原有的丢线搜索重新接管。
// 扫描耗尽或疑似被拿起时，只等稳定窄线，不盲走，也不结束本趟。
Fsm::Cmd Fsm::recoverLine(const LineInfo& line, bool wait) {
    if (avo_.active()) last_pos_ = avo_.side() * GRAY_PITCH_MM;
    avo_.cancel();
    trk_.reset();
    resetStripe();
    finish_full_cnt_ = 0;
    lost_ms_ = lost_search_ms_ = uncertain_ms_ = 0;
    search_reversed_ = false;
    pending_pos_frames_ = 0;
    sonar_clear_ms_ = bend_guard_ms_ = avoid_cd_ms_ = 0;
    obstacle_armed_ = true;
    if (wait || line.all_black) {
        st_ = ST_WAIT_LINE;
        return {0, 0};
    }
    st_ = ST_LOST;
    if (line.narrow) {
        pending_pos_ = line.pos_mm;
        pending_pos_frames_ = 1;
    }
    return searchLostLine(last_pos_);
}

Fsm::Cmd Fsm::sonarDrive() const {
    if (avo_.braking()) return {0, 0};
    if (avo_.phase() == Avoider::PH_DIAGONAL || avo_.phase() == Avoider::PH_PASS) {
        const int pwm = avo_.phase() == Avoider::PH_DIAGONAL ? US_DIAGONAL_PWM : US_PASS_PWM;
        const int16_t target = lroundf(pwm * fminf(1.0f, trk_.baseSpeed() / V_BASE_DEFAULT));
        return {target, target};
    }
    const float speed = avo_.primarySeek() ? US_SEEK_SPEED : US_MANEUVER_SPEED;
    const float scale = fminf(1.0f, trk_.baseSpeed() / speed);
    const float base = avo_.phase() == Avoider::PH_SEEK ? speed * MOTOR_MAX_PWM : 0.0f;
    const int diff = avo_.steer();
    return {int16_t(lroundf((base + diff) * scale)), int16_t(lroundf((base - diff) * scale))};
}
#else
Fsm::Cmd Fsm::avoidanceSteer(const LineInfo& line, float dt) {
    const float base = trk_.baseSpeed();
    const float scale = base > AVOID_BASE_V_MAX ? AVOID_BASE_V_MAX / base : 1.0f;
    return trk_.step(line.pos_mm, avo_.offsetMm(), avo_.speedScale() * scale, dt);
}
#endif

Fsm::Cmd Fsm::raceRecoverTurn() {
    const int16_t base_out = trk_.straight(clampf(trk_.baseSpeed(), 0.0f, START_V_MAX)).left;
    const bool sharp = fabsf(last_pos_) >= 15.0f;
    const int16_t outside = sharp && base_out < SHARP_OUTSIDE_FLOOR ? (int16_t)SHARP_OUTSIDE_FLOOR : base_out;
    const int16_t inside  = sharp ? (int16_t)(-SHARP_REVERSE_FLOOR)
                                  : (int16_t)lroundf((float)base_out * GENTLE_INSIDE_MIN);
    return last_pos_ > 0.0f ? Cmd{outside, inside} : Cmd{inside, outside};
}

/* 固定偏置差速转向：dir > 0 右转（左轮快） */
Fsm::Cmd Fsm::searchSteer(float dir, float v) {
    int base  = (int)(v * (float)MOTOR_MAX_PWM);
    int steer = (int)(dir >= 0.0f ? (float)SEARCH_STEER : -(float)SEARCH_STEER);

    Cmd c;
    c.left  = clamp_i16(base + steer, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    c.right = clamp_i16(base - steer, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    return c;
}

Fsm::Cmd Fsm::searchLostLine(float dir) {
#if USE_ULTRASONIC
    // 黑线在近障一侧消失时，不能改由找线动作继续往障碍方向拐。
    if (approach_side_) return searchSteer(-approach_side_, 0.0f);
#endif
    // 从进入 LOST 起计时。外缘先以 ±370‰ 原地扫，随后 +380/-360‰ 微进。
    const bool pivot = LINE_FOLLOW_PROFILE && fabsf(last_pos_) >= LINE_FOLLOW_LOST_EDGE_MM &&
                       lost_search_ms_ < LINE_FOLLOW_LOST_PIVOT_MS;
    return searchSteer(dir, pivot ? 0.0f : V_SEARCH);
}

#if USE_ULTRASONIC
Fsm::Cmd Fsm::update(const LineInfo& line, float dL, float dR, float dt, bool range_ready,
                     float priorL, float priorR, uint32_t nearest_age_us) {
#else
Fsm::Cmd Fsm::update(const LineInfo& line, float dL, float dR, float dt, bool range_ready) {
#endif
    float dtms = dt * 1000.0f;
    track_limited_ = false;

#if USE_ULTRASONIC
    const float trigger = avo_.params.dist;
    const float guard = fmaxf(US_GUARD_MM, trigger);
    // 巡线时，刚测到近障后同一只探头的一次无回波不能立即解除保护。
    // prior 来自该模块上一次完整测量，不会被 5 ms 控制循环反复刷新。
    const bool following = st_ == ST_TRACK || st_ == ST_LOST;
    const bool missed_left = following && dL == IR_NO_TARGET && priorL <= US_URGENT_MM;
    const bool missed_right = following && dR == IR_NO_TARGET && priorR <= US_URGENT_MM;
    // 旧回波只能限制转向或维持制动，不能冒充新测量启动绕行。
    const bool missed_close = (missed_left && priorL <= guard) || (missed_right && priorR <= guard);
    const float nearest = fminf(dL, dR);
    const bool near_obstacle = nearest <= trigger;
    const float previous = dL < dR ? priorL : priorR;
    const bool both_near = dL <= guard && dR <= guard;
    // 起步刚离开横带或扫线时遇到单侧障碍，先确认主线，再按当前距离决定是否起绕。
    if ((st_ == ST_LOST || st_ == ST_START_CLEAR) && line.narrow && nearest <= guard)
        return recoverLine(line, true);
    if (st_ == ST_WAIT_LINE) {
        sonar_hold_ = !range_ready || both_near;
        if (sonar_hold_ || !line.narrow) {
            pending_pos_frames_ = 0;
            return {0, 0};
        }
        if (pending_pos_frames_ && fabsf(line.pos_mm - pending_pos_) > GRAY_PITCH_MM)
            pending_pos_frames_ = 0;
        pending_pos_ = line.pos_mm;
        if (++pending_pos_frames_ < AVOID_RECOVER_CONFIRM_FRAMES) return {0, 0};
        pending_pos_frames_ = 0;
        last_pos_ = line.pos_mm;
        finish_sweep_after_ms_ = run_ms_ + LINE_FOLLOW_FINISH_COOLDOWN_MS;
        st_ = ST_TRACK; // 本拍继续判断超声，避免先向障碍发出一拍前进指令。
    }
    if (st_ == ST_TRACK) {
        avoid_cd_ms_ = fmaxf(0.0f, avoid_cd_ms_ - dtms);
        // 等两个模块各自至少有一次更新机会，避免把一帧空回波当作障碍已离开。
        if (!obstacle_armed_) {
            sonar_clear_ms_ = range_ready && nearest > avo_.params.warningMm() ? sonar_clear_ms_ + dtms : 0;
            // 冷却后，持续的同侧近障也能重新起绕，无需先把障碍搬走。
            const bool repeated = range_ready && avoid_cd_ms_ <= 0 && line.narrow &&
                                  nearest <= guard && (nearest > trigger || previous <= trigger);
            if (sonar_clear_ms_ >= US_STALE_US / 1000.0f || repeated) obstacle_armed_ = true;
        }
    }
    // 使用大于 20 cm 的自调档时，远处回波需同侧持续接近。
    const bool tracking = st_ == ST_TRACK && obstacle_armed_ && avoid_cd_ms_ <= 0;
    // 近障与灰度短暂全白同时出现也要锁定方向，避免下一帧空回波恢复急弯。
    const bool can_turn = tracking && !line.all_black;
    const bool bend = !line.narrow || fabsf(line.pos_mm) >= US_EDGE_MM;
    // 灰度可能在下一次同侧回波前已回中，不让刚被弯道过滤的旧回波重新触发。
    if (tracking && near_obstacle && bend) bend_guard_ms_ = 2 * US_SLOT_US / 1000.0f;
    else bend_guard_ms_ = fmaxf(0.0f, bend_guard_ms_ - dtms);
    const bool approaching = previous <= avo_.params.warningMm() &&
        previous - nearest >= (bend_guard_ms_ > 0 ? US_BEND_APPROACH_MM : US_APPROACH_MM);
    const bool confirmed = near_obstacle && (nearest <= US_URGENT_MM || approaching);
    // 短距离档提前收速，调回长距离档时沿用原来的接近确认。
    const float slow_range = trigger <= US_URGENT_MM ? avo_.params.warningMm() : trigger;
    sonar_check_ = tracking && nearest < slow_range && !confirmed;
    const int8_t old_side = approach_side_;
    const float caution_l = missed_left ? priorL : dL;
    const float caution_r = missed_right ? priorR : dR;
    approach_side_ = (st_ == ST_TRACK || st_ == ST_LOST) && !confirmed &&
                     fminf(caution_l, caution_r) <= US_URGENT_MM
                   ? (caution_l < caution_r ? -1 : 1) : 0;
    // 停车和原地让位只要求目标侧通畅。斜行、回正、通过、回线均检查两侧。
    const bool path_blocked = st_ == ST_AVOID && nearest <= guard &&
                              (!avo_.turningOut() || (avo_.side() > 0 ? dL : dR) <= guard);
    // 第一次有效回波就已贴近车头，先制动等同侧下一帧，确认仍有转出空间。
    const bool sudden = tracking && nearest <= 105.0f &&
                        previous > avo_.params.warningMm();
    // 两侧都近时，即使距离差大，也不能假设较远侧能容下车身。
    const bool was_held = sonar_hold_ || avo_.waitingClear();
    const bool pivot_start = can_turn && near_obstacle;
    const bool pivot_out = st_ == ST_AVOID && avo_.turningOut() && !line.all_black;
    const bool too_close = nearest < US_STOP_MM && !pivot_start && !pivot_out;
    sonar_hold_ = !range_ready || too_close || both_near || missed_close ||
                  sudden || path_blocked || (nearest <= guard && st_ != ST_AVOID && !can_turn);
    // 取车时回波可能先消失。不能凭这一帧重启外轮，落回主线后再恢复。
    if (was_held && st_ != ST_ARM && !finished() && line.all_black)
        return recoverLine(line, true);
    if (sonar_hold_) {
        if (st_ == ST_ARM) start_ms_ = 0;
        pending_pos_frames_ = 0;
        finish_full_cnt_ = 0;
        resetStripe();
        avo_.resetRecoveryConfirmation();
        trk_.reset();
        return {0, 0};
    }
#else
    (void)range_ready;
    const float trigger = RANGE_TRIGGER_MM;
    // 两侧持续同时触发时，在循迹、避障和搜索中都先停车。
    const bool ambiguous = !LINE_FOLLOW_ONLY && dL < RANGE_TRIGGER_MM && dR < RANGE_TRIGGER_MM &&
                           fabsf(dL - dR) < 60.0f;
    if (!ambiguous) both_cnt_ = 0;
    else if (both_cnt_ < RANGE_CONFIRM_CNT) ++both_cnt_;
    if (st_ != ST_ARM && both_cnt_ >= RANGE_CONFIRM_CNT) {
        if (race_center_ms_ < RACE_ACCEL_CENTER_MS) race_center_ms_ = 0.0f;
        resetStripe();
        avo_.resetRecoveryConfirmation();
        trk_.reset();
        return {0, 0};
    }

#endif
    if (!LINE_FOLLOW_PROFILE && race_center_ms_ < RACE_ACCEL_CENTER_MS) {
        const bool centered = st_ == ST_TRACK && line.narrow &&
            fabsf(line.pos_mm) < RACE_ACCEL_CENTER_MM && dL >= RANGE_TRIGGER_MM && dR >= RANGE_TRIGGER_MM;
        race_center_ms_ = centered ? race_center_ms_ + dtms : 0.0f;
    }

    switch (st_) {

    /* 循迹档在原地确认起步黑带；原比赛档从起点线外起步。 */
    case ST_ARM: {
        if (LINE_FOLLOW_PROFILE) {
            const bool on_start_stripe = __builtin_popcount(line.black_mask) >= LINE_FOLLOW_START_BLACK_N;
            const bool clear = !USE_ULTRASONIC || (dL >= trigger && dR >= trigger);
            start_ms_ = on_start_stripe && clear ? start_ms_ + dtms : 0.0f;
            if (start_ms_ >= ARM_WAIT_MS) {
                start_ms_ = 0.0f;
                st_ = ST_START_CLEAR;
            }
        } else if (millis() - boot_ms_ >= (uint32_t)ARM_WAIT_MS) {
            st_ = ST_START;
        }
        return { 0, 0 };
    }

    case ST_START:
    case ST_START_CLEAR: {
        const bool blocked = !LINE_FOLLOW_ONLY && (dL < trigger || dR < trigger);
        start_obstacle_ms_ = blocked ? start_obstacle_ms_ + dtms : 0.0f;
        if ((USE_ULTRASONIC && blocked) || start_obstacle_ms_ >= START_OBSTACLE_MS) {
            trk_.reset();
            return {0, 0};
        }
        return updateStart(line, dt);
    }

    /* ---------------- 正常循迹 ---------------- */
    case ST_TRACK: {
        run_ms_ += dtms;
        if (!LINE_FOLLOW_PROFILE && line.narrow) last_pos_ = line.pos_mm;

        // 以发车为计时原点。起步等待不计入，提速时同步提前开放终点。
        if (LINE_FOLLOW_PROFILE && finish_arm_narrow_ms_ < LINE_FOLLOW_FINISH_NARROW_MS) {
            const float arm_ms = LINE_FOLLOW_FINISH_ARM_MS * V_BASE_DEFAULT / fmaxf(trk_.baseSpeed(), 0.10f);
            finish_arm_narrow_ms_ = run_ms_ >= arm_ms && line.narrow
                                 ? finish_arm_narrow_ms_ + dtms : 0.0f;
        }
        const bool finish_armed = !LINE_FOLLOW_PROFILE ||
                                  finish_arm_narrow_ms_ >= LINE_FOLLOW_FINISH_NARROW_MS;
        // 高覆盖连续帧独立计数，不能被斜扫窗口切断，也不能借用前一帧的分离黑区。
        if (LINE_FOLLOW_PROFILE)
            finish_full_cnt_ = finish_armed && line.all_black ? finish_full_cnt_ + 1 : 0;
        const bool sweep_enabled = !LINE_FOLLOW_PROFILE || run_ms_ >= finish_sweep_after_ms_;
        if (finish_armed && (finish_full_cnt_ >= ALLBLACK_HOLD ||
                            (sweep_enabled && stripeDetected(line, dtms, 4)))) {
            st_ = ST_FINISH;
            return { 0, 0 };
        }

#if USE_ULTRASONIC
        // 先判断终点，再响应已经确认的近障。
        if (confirmed) {
            avo_.trigger(dL < dR ? -1 : 1);
            trk_.reset();
            resetStripe();
            finish_full_cnt_ = 0;
            lost_ms_ = uncertain_ms_ = sonar_clear_ms_ = 0;
            pending_pos_frames_ = 0;
            obstacle_armed_ = false;
            st_ = ST_AVOID;
            return sonarDrive();
        }
        if (approach_side_ && old_side != approach_side_) {
            // 电机有斜率限制。先发一拍零，清掉上个弯残留的反向轮速。
            trk_.reset();
            track_limited_ = true;
            return {0, 0};
        }
#endif
        float track_pos = line.pos_mm;
        if (LINE_FOLLOW_PROFILE) {
            const bool accepted = acceptTrackPosition(line, track_pos);
            if (!line.lost && !accepted) {
                lost_ms_ = 0.0f;
                uncertain_ms_ += dtms;
                if (lineIsSlightlyWide(line, last_pos_, GRAY_PITCH_MM)) {
                    track_limited_ = true;
                    if (uncertain_ms_ >= LINE_FOLLOW_WIDE_GRACE_MS) {
#if USE_ULTRASONIC
                        return recoverLine(line);
#else
                        return {0, 0};
#endif
                    }
                    return trackLine(last_pos_, dt, LINE_FOLLOW_WIDE_SPEED_SCALE);
                }
                track_limited_ = uncertain_ms_ >= LINE_FOLLOW_UNCERTAIN_SLOW_MS;
                if (uncertain_ms_ >= LINE_FOLLOW_UNCERTAIN_STOP_MS) {
#if USE_ULTRASONIC
                    return recoverLine(line);
#else
                    return {0, 0};
#endif
                }
                const float scale = track_limited_ ? 0.75f : 1.0f;
                return trackLine(last_pos_, dt, scale);
            }
            uncertain_ms_ = 0.0f;
            if (accepted) last_pos_ = track_pos;
        }

        /* 丢线确认 */
        if (line.lost) {
            lost_ms_ += dtms;
            if (lost_ms_ > (float)LOST_CONFIRM_MS) {
                st_ = ST_LOST;
                lost_search_ms_ = 0.0f;
                search_reversed_ = false;
                pending_pos_frames_ = 0;
                if (!LINE_FOLLOW_PROFILE && last_pos_ != 0.0f) return raceRecoverTurn();
                return searchLostLine(last_pos_);
            }
            if (!LINE_FOLLOW_PROFILE) {
                if (last_pos_ != 0.0f) return raceRecoverTurn();
                return trk_.straight(clampf(trk_.baseSpeed(), 0.0f, START_V_MAX));
            }
            // 普通的短白缝沿用最后的线位，避免弯中插入直行指令。
            return trackLine(last_pos_, dt);
        } else {
            lost_ms_ = 0.0f;
        }

#if !LINE_FOLLOW_PROFILE
        /* 障碍触发（带迟滞 + 冷却） */
        const float near = (dL < dR) ? dL : dR;
        if (near > RANGE_CLEAR_MM) obstacle_armed_ = true;

        if (avoid_cd_ms_ > 0.0f) avoid_cd_ms_ -= dtms;

        // 红外按控制周期去抖。
        if (near < RANGE_TRIGGER_MM) {
            if (obst_cnt_ < RANGE_CONFIRM_CNT) ++obst_cnt_;
        } else {
            obst_cnt_ = 0;
        }

        if (obstacle_armed_ && avoid_cd_ms_ <= 0.0f && obst_cnt_ >= RANGE_CONFIRM_CNT) {
            int8_t side = (dL < dR) ? -1 : +1;   /* 近的一侧就是障碍侧 */
            avo_.trigger(side);
            resetStripe();
            obstacle_armed_ = false;
            obst_cnt_       = 0;
            st_ = ST_AVOID;
            return avoidanceSteer(line, dt);
        }

#elif USE_ULTRASONIC
        // 直线提前降速，保留 C2 急弯转向能力。
        const float approach_speed = trigger <= US_URGENT_MM ? US_APPROACH_SPEED : V_AVOID;
        // 同侧两帧间隔 200 ms。快速接近时短刹，剩余时间低速跟线，防止跳过 8–12 cm。
        // 按回波实际时间计，不能让每个 5 ms 控制周期都重启短刹。
        if (sonar_check_ && !bend && trigger < US_GUARD_MM && nearest <= 165.0f &&
            (previous - nearest >= 20.0f || nearest < 130.0f) &&
            nearest_age_us < (nearest <= 140.0f ? 130000U : 80000U)) {
            track_limited_ = true;
            return {0, 0};
        }
        if (sonar_check_ && !bend && trk_.baseSpeed() > approach_speed) {
            track_limited_ = true;
            return trackLine(track_pos, dt, approach_speed / trk_.baseSpeed());
        }
#endif
        return trackLine(track_pos, dt);
    }

    /* ---------------- 避障中 ---------------- */
    case ST_AVOID: {
        run_ms_ += dtms;
#if USE_ULTRASONIC
        avo_.update(line, dt, nearest > guard);
#else
        avo_.update(line, dt);
        if (!line.lost && !avo_.searchingForLine()) last_pos_ = line.pos_mm;
#endif

        if (avo_.timedOut()) {
#if USE_ULTRASONIC
            return recoverLine(line);
#else
            st_ = ST_FINISH;
            return {0, 0};
#endif
        }

        if (!avo_.active()) {
#if USE_ULTRASONIC
            // 已确认主线。新线位可能已经越过车头中心，后续找线方向只由当前线位决定。
            last_pos_ = line.pos_mm;
            pending_pos_frames_ = 0;
            lost_ms_ = uncertain_ms_ = 0;
            finish_sweep_after_ms_ = run_ms_ + LINE_FOLLOW_FINISH_COOLDOWN_MS;
            trk_.reset();
#endif
            avoid_cd_ms_ = (float)AVOID_COOLDOWN_MS;
            st_ = ST_TRACK;
            return trackLine(line.pos_mm, dt);
        }

#if USE_ULTRASONIC
        trk_.reset();
        return sonarDrive();
#else
        /* 盲走段：线在视场外，只能直行 */
        if (avo_.straightMode()) {
            return trk_.straight(V_AVOID);
        }

        /* 回线未确认时继续定向搜索，黑字候选不进入循迹控制器。 */
        if (line.lost || avo_.searchingForLine()) {
            trk_.reset();
            return searchSteer(avo_.searchDir(), V_SEARCH);
        }

        return avoidanceSteer(line, dt);
#endif
    }

    /* ---------------- 丢线搜索 ---------------- */
    case ST_LOST: {
        run_ms_ += dtms;
        lost_search_ms_ += dtms;
#if USE_ULTRASONIC
        if (approach_side_ && old_side != approach_side_) return {0, 0};
#endif

        const float track_pos = line.pos_mm;
        bool recovered = !line.lost;
        if (LINE_FOLLOW_PROFILE) {
            // 扫线时黑线会横穿探头。只比较相邻两帧干净窄线，不拿丢线前的位置作锚点。
            recovered = line.narrow && pending_pos_frames_ != 0 &&
                        fabsf(track_pos - pending_pos_) <= LOST_SWEEP_STEP_MM;
            pending_pos_frames_ = line.narrow && !recovered ? 1 : 0;
            pending_pos_ = track_pos;
        }
        if (recovered) {
            if (LINE_FOLLOW_PROFILE) {
                resetStripe();
                finish_full_cnt_ = 0;
                finish_sweep_after_ms_ = run_ms_ + LINE_FOLLOW_FINISH_COOLDOWN_MS;
            }
            // 扫至中央或对侧时先发一拍零指令，清掉电机仍在爬坡退出的反转量。
            // 同侧外缘直接接续急弯。两种路径均用当前实测位置初始化 D 项。
            const float sweep_dir = (last_pos_ >= 0.0f ? 1.0f : -1.0f) * (search_reversed_ ? -1.0f : 1.0f);
            const bool neutral = LINE_FOLLOW_PROFILE && sweep_dir * track_pos <= 1.5f * GRAY_PITCH_MM;
            st_ = ST_TRACK;
            lost_ms_ = 0.0f;
            lost_search_ms_ = 0.0f;
            trk_.reset();
            last_pos_ = track_pos;
            const Cmd cmd = trackLine(track_pos, dt);
            return neutral ? Cmd{0, 0} : cmd;
        }

        const float giveup_ms = LINE_FOLLOW_PROFILE ? LINE_FOLLOW_LOST_GIVEUP_MS : LOST_GIVEUP_MS;
        const bool starting = LINE_FOLLOW_PROFILE && run_ms_ < LINE_FOLLOW_START_RETRY_MS;
        if (!starting && lost_search_ms_ > giveup_ms) {
#if USE_ULTRASONIC
            return recoverLine(line, true);
#else
            st_ = ST_FINISH;              /* 放弃，停车，别出界 */
            return { 0, 0 };
#endif
        }

        if (!LINE_FOLLOW_PROFILE && last_pos_ != 0.0f &&
            lost_ms_ + lost_search_ms_ < RACE_KEEP_TURN_MS) return raceRecoverTurn();

        float dir = (last_pos_ >= 0.0f) ? 1.0f : -1.0f;
        // 换向临界点刚看到窄线时再等一拍，换向后不再受新候选影响。
        const bool confirming = LINE_FOLLOW_PROFILE && pending_pos_frames_ != 0 &&
            lost_search_ms_ <= LOST_REVERSE_MS + dtms;
        if (lost_search_ms_ > (float)LOST_REVERSE_MS && !confirming) search_reversed_ = true;
        if (search_reversed_) dir = -dir;
        return searchLostLine(dir);
    }

    /* ---------------- 停车 ---------------- */
    case ST_START_TIMEOUT:
    case ST_FINISH:
    default:
        return { 0, 0 };
    }
}
