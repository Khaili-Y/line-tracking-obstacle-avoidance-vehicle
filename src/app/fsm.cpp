#include "app/fsm.h"
#include "algo/pid.h"

namespace {
constexpr float LINE_FOLLOW_LOST_EDGE_MM = 2.5f * GRAY_PITCH_MM;
#if LINE_FORWARD
constexpr float CORNER_CONTINUE_MS = 650.0f;
constexpr float OUTERMOST_CONTINUE_MS = 850.0f;
#if USE_ULTRASONIC
constexpr float REJOIN_SPEED = 0.20f; // 进入电机死区补偿前的基准
constexpr int REJOIN_MAX_PWM = 280;
#endif
#else
constexpr float LINE_FOLLOW_LOST_PIVOT_MS = 180.0f;
#endif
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
#if LINE_FORWARD
    center_dir_ = 1;
    centered_ms_ = 0;
#if USE_ULTRASONIC
    line_priority_ = false;
    last_left_bend_ms_ = last_right_bend_ms_ = -1000;
#endif
#endif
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
    sonar_clear_ms_ = 0;
#endif
}

const char* Fsm::stateName() const {
#if USE_ULTRASONIC
    if (sonar_hold_ && !finished()) return "SONAR_HOLD";
    if (avo_.timedOut()) return avo_.phaseName();
    if (st_ == ST_AVOID) return avo_.phaseName();
#if LINE_FORWARD
    if (line_priority_ && st_ == ST_TRACK) return "REJOIN";
    if (line_priority_ && st_ == ST_LOST) return "REJOIN_SEEK";
#endif
    if (st_ == ST_TRACK && track_limited_) return "SLOW";
#endif
    switch (st_) {
        case ST_ARM:    return "ARM";
        case ST_START:  return "START";
        case ST_START_CLEAR: return "START_CLEAR";
        case ST_TRACK:  return "TRACK";
        case ST_AVOID:  return "AVOID";
        case ST_LOST:   return "LOST";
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
            st_ = ST_START_TIMEOUT;
            return {0, 0};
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
#if BOOT_RACE_START
        // 起步长时间仍未看到窄线，接入已有的向前找线，不能静止等线。
        if (!line.narrow) return beginLostSearch();
#else
        st_ = ST_START_TIMEOUT;
        return {0, 0};
#endif
    }

    const bool leaving_stripe = clear_ms_ < START_STRAIGHT_EXIT_MS;
    const bool confirm_narrow = LINE_FOLLOW_PROFILE && !BOOT_RACE_START ? line.active <= 3 : line.narrow;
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
#if BOOT_RACE_START
        // 发车顺序为白底、起点带、纵向窄线。前两段均以巡航目标直行。
        return trk_.straight(base);
#else
        return trk_.straight(LINE_FOLLOW_PROFILE && !line.lost ? base : speed);
#endif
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
#if LINE_FORWARD
    if (line_priority_) {
        // 贴近道具时仍按 PD 选方向。只允许内侧滑行，避免继续反打顶住障碍。
        if (trk_.baseSpeed() > REJOIN_SPEED)
            speed_scale = fminf(speed_scale, REJOIN_SPEED / trk_.baseSpeed());
        const Cmd cmd = trk_.step(pos_mm, 0.0f, speed_scale, dt, true);
        return {clamp_i16(cmd.left, 0, REJOIN_MAX_PWM), clamp_i16(cmd.right, 0, REJOIN_MAX_PWM)};
    }
#endif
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
    return trk_.step(pos_mm, 0.0f, speed_scale, dt, true);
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
#if LINE_FORWARD
void Fsm::preferLine() {
    if (line_priority_) return;
    line_priority_ = true;
    obstacle_armed_ = false;
    avoid_cd_ms_ = AVOID_COOLDOWN_MS;
    sonar_clear_ms_ = 0;
    continuing_corner_ = false;
}
#endif

Fsm::Cmd Fsm::startSonarAvoidance(const LineInfo& line, float dL, float dR) {
    // 只在首次触发时选方向。左右相等时沿用右障左绕的约定。
    const int8_t side = dL < dR ? -1 : 1;
#if LINE_FORWARD
    // 刚向让位侧转过弯，主线又扫回车头中间或另一侧。此时不能沿旧航向长驱直入。
    const float bend_ms = side > 0 ? last_left_bend_ms_ : last_right_bend_ms_;
    const bool returning = run_ms_ - bend_ms <= 700 && line.narrow && line.pos_mm * side >= 0;
    avo_.trigger(side, line, returning, fminf(dL, dR) < US_STOP_MM);
    last_left_bend_ms_ = last_right_bend_ms_ = -1000;
#else
    avo_.trigger(side, line);
#endif
    trk_.reset();
    resetStripe();
    finish_full_cnt_ = 0;
    lost_ms_ = lost_search_ms_ = uncertain_ms_ = sonar_clear_ms_ = 0;
    pending_pos_frames_ = 0;
    obstacle_armed_ = false;
    st_ = ST_AVOID;
    return sonarDrive();
}

Fsm::Cmd Fsm::sonarDrive() const {
    // 独立的通过基准；下调巡航速度时，两个轮子的目标同比缩小。
    if (avo_.phase() == Avoider::PH_PASS || avo_.phase() == Avoider::PH_DIAGONAL) {
        float speed = US_PASS_SPEED;
#if LINE_FORWARD
        if (avo_.bendPass()) speed = V_AVOID;
        if (avo_.bendDiagonal()) speed = 0.26f;
#endif
        const int16_t pass = lroundf(fminf(trk_.baseSpeed(), speed) * MOTOR_MAX_PWM);
        return {pass, pass};
    }
    const float scale = fminf(1.0f, trk_.baseSpeed() / US_MANEUVER_SPEED);
#if LINE_FORWARD
    if (avo_.tightDeparture() || avo_.initialTurn()) {
        // 弯中已向让位侧偏转时先小幅前进、大差速转出，降低前轮切进箱角的风险。
        const int16_t outer = lroundf(410 * scale);
        const int16_t inner = lroundf((avo_.tightDeparture() ? -400 : -320) * scale);
        return avo_.side() > 0 ? Cmd{inner, outer} : Cmd{outer, inner};
    }
#endif
    const bool turning = avo_.phase() == Avoider::PH_OUT || avo_.phase() == Avoider::PH_ALIGN;
    const float base = turning ? (US_OUTER_PWM + US_INNER_PWM) / 2 : US_MANEUVER_SPEED * MOTOR_MAX_PWM;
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

Fsm::Cmd Fsm::beginLostSearch() {
    st_ = ST_LOST;
    lost_search_ms_ = 0.0f;
    search_reversed_ = false;
    pending_pos_frames_ = 0;
#if LINE_FORWARD
    // 仅在已确认的线位跑到最外两格后才补转。绕行后无参考线位时直接前进扫线。
    continuing_corner_ = fabsf(last_pos_) >= LINE_FOLLOW_LOST_EDGE_MM;
#if USE_ULTRASONIC
    if (line_priority_) continuing_corner_ = false;
#endif
#endif
    if (!LINE_FOLLOW_PROFILE && last_pos_ != 0.0f) return raceRecoverTurn();
    return searchLostLine(initialSearchDir());
}

Fsm::Cmd Fsm::searchLostLine(float dir) {
#if LINE_FORWARD
    // 每次丢线只补一次弯。每拍先处理近障和回线，无需等计时结束。
    const float cruise = fminf(trk_.baseSpeed(), 0.34f);
    if (continuing_corner_) {
        // 只有最后压在最外单路才延长补转。普通白缝和绕行后的找线不变。
        const float corner_ms = fabsf(last_pos_) >= 3.5f * GRAY_PITCH_MM
            ? OUTERMOST_CONTINUE_MS : CORNER_CONTINUE_MS;
        if (lost_search_ms_ < corner_ms) {
            // 延续最外侧探头的急弯差速，保留正的合速度，降档时同步缩小。
            const float scale = cruise / 0.34f;
            const int16_t outer = lroundf(LINE_FORWARD_OUTER_PWM * scale);
            const int16_t inner = lroundf(LINE_FORWARD_INNER_PWM * scale);
            return dir > 0 ? Cmd{outer, inner} : Cmd{inner, outer};
        }
        continuing_corner_ = false;
        lost_search_ms_ -= corner_ms;
    }
    // 先向最后见线侧走半个弧段，然后左右交替。将时钟限制在一个周期内，
    // 避免长时间无有效窄线时浮点数精度下降。两个轮组都给前进目标。
    constexpr float half_arc_ms = 540.0f;
    if (lost_search_ms_ >= 4 * half_arc_ms) lost_search_ms_ -= 4 * half_arc_ms;
    const bool opposite = lost_search_ms_ >= half_arc_ms && lost_search_ms_ < 3 * half_arc_ms;
    const bool right = (dir >= 0) != opposite;
#if USE_ULTRASONIC
    if (line_priority_) {
        const float scale = cruise / 0.34f;
        const int16_t outer = lroundf(REJOIN_MAX_PWM * scale);
        const int16_t inner = lroundf(150 * scale);
        return right ? Cmd{outer, inner} : Cmd{inner, outer};
    }
#endif
    // 扫线时收外轮，减少未确认主线时向前跑出的距离。
    const int16_t outer = lroundf(cruise * (290.0f / 0.34f));
    const int16_t inner = lroundf(cruise * (180.0f / 0.34f));
    return right ? Cmd{outer, inner} : Cmd{inner, outer};
#else
    // 从进入 LOST 起计时。外缘先以 ±370‰ 原地扫，随后 +380/-360‰ 微进。
    const bool pivot = LINE_FOLLOW_PROFILE && fabsf(last_pos_) >= LINE_FOLLOW_LOST_EDGE_MM &&
                       lost_search_ms_ < LINE_FOLLOW_LOST_PIVOT_MS;
    return searchSteer(dir, pivot ? 0.0f : V_SEARCH);
#endif
}

Fsm::Cmd Fsm::update(const LineInfo& line, float dL, float dR, float dt, bool range_ready) {
    float dtms = dt * 1000.0f;
    track_limited_ = false;

#if USE_ULTRASONIC
    const float trigger = avo_.params.dist;
    const float nearest = fminf(dL, dR);
    const auto near = [trigger](float mm) { return LINE_FORWARD ? mm <= trigger : mm < trigger; };
    const bool near_obstacle = near(nearest);
    const bool following = st_ == ST_TRACK || (LINE_FORWARD && st_ == ST_LOST);
    if (following) {
        avoid_cd_ms_ = fmaxf(0.0f, avoid_cd_ms_ - dtms);
        // 等两个模块各自至少有一次更新机会，避免把一帧空回波当作障碍已离开。
        if (!obstacle_armed_) {
            sonar_clear_ms_ = range_ready && nearest > avo_.params.warningMm() ? sonar_clear_ms_ + dtms : 0;
            if (sonar_clear_ms_ >= US_STALE_US / 1000.0f && (!LINE_FORWARD || avoid_cd_ms_ <= 0)) {
                obstacle_armed_ = true;
#if LINE_FORWARD
                line_priority_ = false;
#endif
            }
        }
    }
    const bool can_turn = following && obstacle_armed_ && avoid_cd_ms_ <= 0 && (LINE_FORWARD || !line.lost);
    bool turning_out = avo_.phase() == Avoider::PH_OUT || avo_.phase() == Avoider::PH_DIAGONAL ||
                             avo_.phase() == Avoider::PH_ALIGN;
#if LINE_FORWARD
    // 回正后短时残留的原侧回波，不应抹掉已经确认的回弯方向。
    if (line.lost && avo_.waitingForClearance()) turning_out = true;
#endif
    // 区分原障碍所在一侧与打算驶入的绕行路径。
    const bool path_blocked = st_ == ST_AVOID && near_obstacle &&
                              (!turning_out || near(avo_.side() > 0 ? dL : dR));
    // 前进找线版两侧同时报近时，首次按较近侧选向。已在绕行则继续该次动作，
    // 不能再由 path_blocked 抢回控制，也不能用第二个回波重新选向。
    const bool both_near = near(dL) && near(dR);
    const bool follow_plan = LINE_FORWARD && both_near && (can_turn || st_ == ST_AVOID);
    const bool blocked = both_near || path_blocked || (near_obstacle && st_ != ST_AVOID && !can_turn);
    // 车头转离障碍时，原障碍侧可能短暂变近。只要让位侧空着就允许完成转出。
    const bool escaping = LINE_FORWARD && st_ == ST_AVOID && avo_.phase() == Avoider::PH_OUT &&
                          !path_blocked;
    // 直装探头在弯中可能第一次就读到 36 mm。仅在允许新绕行且另一侧有空间时，
    // 立即向空侧转出。起步、双侧贴近、冷却和已进入的绕行动作保留原判定。
    const bool late_entry = LINE_FORWARD && can_turn && near_obstacle && !both_near;
    const bool obstructed = (nearest < US_STOP_MM && !escaping && !late_entry) ||
                            (!follow_plan && blocked);
    // 只有前进找线版在赛道行驶中把受阻交给循线。起步和测距失效仍停车。
    const bool fallback = LINE_FORWARD && (following || st_ == ST_AVOID) && obstructed;
    sonar_hold_ = !range_ready || (obstructed && !fallback);
    if (sonar_hold_) {
        if (st_ == ST_ARM) start_ms_ = 0;
        finish_full_cnt_ = 0;
        resetStripe();
        avo_.resetRecoveryConfirmation();
        trk_.reset();
        return {0, 0};
    }
#if LINE_FORWARD
    if (fallback && following) preferLine();
#endif
    const bool start_avoid = near_obstacle && can_turn && !fallback;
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

    /* 比赛双超声档由主循环在按键后才允许更新，计时与灰度无关。 */
    case ST_ARM: {
        if (LINE_FOLLOW_PROFILE) {
            const bool start_allowed = BOOT_RACE_START ||
                __builtin_popcount(line.black_mask) >= LINE_FOLLOW_START_BLACK_N;
            const bool clear = !USE_ULTRASONIC || (dL >= trigger && dR >= trigger);
            start_ms_ = start_allowed && clear ? start_ms_ + dtms : 0.0f;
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
        // 先判断终点，再响应近障。线位跳变或宽黑区的确认不能掩盖近障。
        if (start_avoid) return startSonarAvoidance(line, dL, dR);
#endif
#if BOOT_RACE_START
        // 车头可能先压上纵向主线，再驶过起点横线。不要把宽黑识别成转弯或停车。
        if (run_ms_ < 2000 && line.active >= LINE_FOLLOW_START_BLACK_N) {
            lost_ms_ = uncertain_ms_ = 0;
            pending_pos_frames_ = 0;
            last_pos_ = 0;
            trk_.reset();
            return trackLine(0, dt, nearest < avo_.params.warningMm() ? 0.65f : 1.0f);
        }
#endif
        float track_pos = line.pos_mm;
        if (LINE_FOLLOW_PROFILE) {
            const bool accepted = acceptTrackPosition(line, track_pos);
            if (!line.lost && !accepted) {
                lost_ms_ = 0.0f;
                uncertain_ms_ += dtms;
#if USE_ULTRASONIC && LINE_FORWARD
                // 道具阴影或分离图案持续遮住主线，改用前进搜索，不能原地等线。
                if (line_priority_ && uncertain_ms_ >= LINE_FOLLOW_UNCERTAIN_STOP_MS)
                    return beginLostSearch();
#endif
                if (lineIsSlightlyWide(line, last_pos_, GRAY_PITCH_MM)) {
                    track_limited_ = true;
                    if (uncertain_ms_ >= LINE_FOLLOW_WIDE_GRACE_MS) return {0, 0};
                    return trackLine(last_pos_, dt, LINE_FOLLOW_WIDE_SPEED_SCALE);
                }
                track_limited_ = uncertain_ms_ >= LINE_FOLLOW_UNCERTAIN_SLOW_MS;
                if (uncertain_ms_ >= LINE_FOLLOW_UNCERTAIN_STOP_MS) return {0, 0};
                const float scale = track_limited_ ? 0.75f : 1.0f;
                return trackLine(last_pos_, dt, scale);
            }
            uncertain_ms_ = 0.0f;
#if LINE_FORWARD
#if USE_ULTRASONIC
            // 使用已通过跳变确认的窄线，不让地图的零星黑点单独触发提前回拐。
            if (accepted && line.narrow && !line_priority_) {
                if (track_pos <= -1.5f * GRAY_PITCH_MM) last_left_bend_ms_ = run_ms_;
                if (track_pos >=  1.5f * GRAY_PITCH_MM) last_right_bend_ms_ = run_ms_;
            }
#endif
            // S 弯中线位从一侧移到正中后立刻消失，先沿刚才的横移方向搜。
            // 长时间居中则没有方向依据，恢复默认右扫。全白期间保持本次判向。
            if (accepted && track_pos == 0.0f) {
                if (last_pos_ != 0.0f) {
                    center_dir_ = last_pos_ > 0.0f ? -1 : 1;
                    centered_ms_ = 0;
                }
                centered_ms_ += dtms;
                if (centered_ms_ > 120.0f) center_dir_ = 1;
            }
#endif
            if (accepted) last_pos_ = track_pos;
        }

        /* 丢线确认 */
        if (line.lost) {
            lost_ms_ += dtms;
            if (lost_ms_ > (float)LOST_CONFIRM_MS) return beginLostSearch();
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
        if (nearest < avo_.params.warningMm() && trk_.baseSpeed() > V_AVOID) {
            track_limited_ = true;
            return trackLine(track_pos, dt, V_AVOID / trk_.baseSpeed());
        }
#endif
        return trackLine(track_pos, dt);
    }

    /* ---------------- 避障中 ---------------- */
    case ST_AVOID: {
        run_ms_ += dtms;
#if USE_ULTRASONIC
        if (!fallback) avo_.update(line, dt, nearest > avo_.params.warningMm());
#else
        avo_.update(line, dt);
        if (!line.lost && !avo_.searchingForLine()) last_pos_ = line.pos_mm;
#endif

#if USE_ULTRASONIC && LINE_FORWARD
        // 转出失败、绕行受阻或定向搜索耗尽，均不能被当成到达终点。
        if (fallback || avo_.timedOut()) {
            const int side = avo_.side();
            const bool exhausted = avo_.phase() == Avoider::PH_TIMEOUT;
            avo_.cancel();
            if (!exhausted) preferLine();
            if (exhausted || !line.narrow) {
                // 右障左绕后主线在右，左障相反。没有可靠线位时从该侧向前扫。
                center_dir_ = side;
                centered_ms_ = 0;
                last_pos_ = 0;
                avoid_cd_ms_ = AVOID_COOLDOWN_MS;
                trk_.reset();
                return beginLostSearch();
            }
            // 转出时主线仍在视场内，当拍从下方的正常回线入口接回 PD。
        }
#else
        if (avo_.timedOut()) {
            st_ = ST_FINISH;
            return {0, 0};
        }
#endif

        if (!avo_.active()) {
#if USE_ULTRASONIC
            // 已确认主线。新线位可能已经越过车头中心，后续找线方向只由当前线位决定。
#if LINE_FORWARD
            center_dir_ = 1;
            centered_ms_ = 0;
#endif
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
#if USE_ULTRASONIC && LINE_FORWARD
        // 已通过测距就绪和防重复触发检查，无需等灰度回线。
        if (start_avoid) return startSonarAvoidance(line, dL, dR);
#endif
        lost_search_ms_ += dtms;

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
            // 对转搜索版需要一拍零指令释放反转。前进搜索直接接续 PD。
#if LINE_FORWARD
            center_dir_ = 1;
            centered_ms_ = 0;
#endif
            const float sweep_dir = (last_pos_ >= 0.0f ? 1.0f : -1.0f) * (search_reversed_ ? -1.0f : 1.0f);
            const bool neutral = !LINE_FORWARD && LINE_FOLLOW_PROFILE &&
                                 sweep_dir * track_pos <= 1.5f * GRAY_PITCH_MM;
            st_ = ST_TRACK;
            lost_ms_ = 0.0f;
            lost_search_ms_ = 0.0f;
            trk_.reset();
            last_pos_ = track_pos;
            const Cmd cmd = trackLine(track_pos, dt);
            return neutral ? Cmd{0, 0} : cmd;
        }

#if LINE_FORWARD
        return searchLostLine(initialSearchDir());
#else
        const float giveup_ms = LINE_FOLLOW_PROFILE ? LINE_FOLLOW_LOST_GIVEUP_MS : LOST_GIVEUP_MS;
        const bool starting = LINE_FOLLOW_PROFILE && run_ms_ < LINE_FOLLOW_START_RETRY_MS;
        if (!starting && lost_search_ms_ > giveup_ms) {
            st_ = ST_FINISH;              /* 放弃，停车，别出界 */
            return { 0, 0 };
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
#endif
    }

    /* ---------------- 停车 ---------------- */
    case ST_START_TIMEOUT:
    case ST_FINISH:
    default:
        return { 0, 0 };
    }
}
