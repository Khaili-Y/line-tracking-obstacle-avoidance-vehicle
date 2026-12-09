#include "app/fsm.h"
#include "algo/pid.h"

void Fsm::begin() {
    trk_.setGains(KP_DEFAULT, KD_DEFAULT);
    trk_.setBaseSpeed(V_BASE_DEFAULT);
    trk_.reset();
    avo_.cancel();
    boot_ms_ = millis();
    st_ = ST_ARM;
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
}

const char* Fsm::stateName() const {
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

    // 以默认速度折算观测时间；低速过同一条斜线需要更长的窗口。
    if (sweep_ms_ >= STRIPE_SWEEP_MS) resetStripe();
    const float sweep_scale = clampf(trk_.baseSpeed() / V_BASE_DEFAULT, 0.1f, 1.0f);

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
    const bool stripe = line.all_black ||
        (sweep_confirmed && __builtin_popcount(sweep_mask_) >= FINISH_BLACK_N);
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
    if (start_ms_ >= START_CLEAR_TIMEOUT_MS || lost_ms_ >= START_GAP_MS) {
        st_ = ST_START_TIMEOUT;
        return {0, 0};
    }

    const bool leaving_stripe = clear_ms_ < START_STRAIGHT_EXIT_MS;
    if (line.all_black || line.lost ||
        (leaving_stripe && (line.active > 3 || fabsf(line.pos_mm) > 20.0f))) {
        clear_ms_ = 0.0f;
        trk_.reset();
        return trk_.straight(speed);
    }

    if (leaving_stripe) {
        clear_ms_ += dtms * speed / START_V_MAX;
        return trk_.straight(speed);
    }

    last_pos_ = line.pos_mm;
    const Cmd cmd = trk_.step(line.pos_mm, 0.0f, base > speed ? speed / base : 1.0f, dt);
    // 按实际发出的前进命令折算。低速设置和转弯降速都延长过线余量。
    const float straight_pwm = START_V_MAX * MOTOR_MAX_PWM;
    clear_ms_ += dtms * clampf((cmd.left + cmd.right) / (2.0f * straight_pwm), 0.0f, 1.0f);
    if (clear_ms_ >= START_CLEAR_MS) st_ = ST_TRACK;
    return cmd;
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

Fsm::Cmd Fsm::update(const LineInfo& line, float dL, float dR, float dt) {
    float dtms = dt * 1000.0f;

    // 两侧持续同时触发时，在循迹、避障和搜索中都先停车。
    const bool ambiguous = dL < IR_TRIGGER_MM && dR < IR_TRIGGER_MM &&
                           fabsf(dL - dR) < 60.0f;
    if (!ambiguous) both_cnt_ = 0;
    else if (both_cnt_ < IR_CONFIRM_CNT) ++both_cnt_;
    if (st_ != ST_ARM && both_cnt_ >= IR_CONFIRM_CNT) {
        resetStripe();
        trk_.reset();
        return {0, 0};
    }

    switch (st_) {

    /* 车停在线外，给出发指令后留时间放手。 */
    case ST_ARM: {
        if (millis() - boot_ms_ >= (uint32_t)ARM_WAIT_MS) {
            st_ = ST_START;
        }
        return { 0, 0 };
    }

    case ST_START:
    case ST_START_CLEAR: {
        const bool blocked = dL < IR_TRIGGER_MM || dR < IR_TRIGGER_MM;
        start_obstacle_ms_ = blocked ? start_obstacle_ms_ + dtms : 0.0f;
        if (start_obstacle_ms_ >= START_OBSTACLE_MS) {
            trk_.reset();
            return {0, 0};
        }
        return updateStart(line, dt);
    }

    /* ---------------- 正常循迹 ---------------- */
    case ST_TRACK: {
        run_ms_ += dtms;
        if (!line.lost) last_pos_ = line.pos_mm;

        // 四路只作为横线候选的入口；确认后保留斜扫中段的窄黑区记录。
        if (stripeDetected(line, dtms, 4)) {
            st_ = ST_FINISH;
            return { 0, 0 };
        }

        /* 丢线确认 */
        if (line.lost) {
            lost_ms_ += dtms;
            if (lost_ms_ > (float)LOST_CONFIRM_MS) {
                st_ = ST_LOST;
                lost_search_ms_ = 0.0f;
                return searchSteer(last_pos_ >= 0.0f ? 1.0f : -1.0f, V_SEARCH);
            }
        } else {
            lost_ms_ = 0.0f;
        }

        /* 障碍触发（带迟滞 + 冷却） */
        float near = (dL < dR) ? dL : dR;
        if (near > IR_CLEAR_MM) obstacle_armed_ = true;

        if (avoid_cd_ms_ > 0.0f) avoid_cd_ms_ -= dtms;

        /* 连续命中计数：赛段标识（120×50×120 立柱，就摆在赛道边）和
         * 起终点两侧的计时光电门，车擦边经过都会让红外闪一下。
         * 只有连续 IR_CONFIRM_CNT 个周期都在触发区，才认为是真障碍。 */
        if (near < IR_TRIGGER_MM) {
            if (obst_cnt_ < 255) obst_cnt_++;
        } else {
            obst_cnt_ = 0;
        }

        if (obstacle_armed_ && avoid_cd_ms_ <= 0.0f && obst_cnt_ >= IR_CONFIRM_CNT) {
            int8_t side = (dL < dR) ? -1 : +1;   /* 近的一侧就是障碍侧 */
            avo_.trigger(side);
            resetStripe();
            obstacle_armed_ = false;
            obst_cnt_       = 0;
            st_ = ST_AVOID;
            return trk_.step(line.pos_mm, avo_.offsetMm(), avo_.speedScale(), dt);
        }

        return trk_.step(line.pos_mm, 0.0f, 1.0f, dt);
    }

    /* ---------------- 避障中 ---------------- */
    case ST_AVOID: {
        run_ms_ += dtms;
        avo_.update(line, dt);
        if (!line.lost) last_pos_ = line.pos_mm;

        if (avo_.timedOut()) {
            st_ = ST_FINISH;
            return {0, 0};
        }

        if (!avo_.active()) {
            avoid_cd_ms_ = (float)AVOID_COOLDOWN_MS;
            st_ = ST_TRACK;
            return trk_.step(line.pos_mm, 0.0f, 1.0f, dt);
        }

        /* 盲走段：线在视场外，只能直行 */
        if (avo_.straightMode()) return trk_.straight(V_AVOID);

        /* 回线段但线还没抓到 → 朝线的方向蛇形搜索 */
        if (line.lost) return searchSteer(avo_.searchDir(), V_SEARCH);

        return trk_.step(line.pos_mm, avo_.offsetMm(), avo_.speedScale(), dt);
    }

    /* ---------------- 丢线搜索 ---------------- */
    case ST_LOST: {
        run_ms_ += dtms;
        lost_search_ms_ += dtms;

        if (!line.lost) {
            st_ = ST_TRACK;
            lost_ms_ = 0.0f;
            trk_.reset();
            last_pos_ = line.pos_mm;
            return trk_.step(line.pos_mm, 0.0f, 1.0f, dt);
        }

        if (lost_search_ms_ > (float)LOST_GIVEUP_MS) {
            st_ = ST_FINISH;              /* 放弃，停车，别出界 */
            return { 0, 0 };
        }

        float dir = (last_pos_ >= 0.0f) ? 1.0f : -1.0f;
        if (lost_search_ms_ > (float)LOST_REVERSE_MS) dir = -dir;
        return searchSteer(dir, V_SEARCH);
    }

    /* ---------------- 停车 ---------------- */
    case ST_START_TIMEOUT:
    case ST_FINISH:
    default:
        return { 0, 0 };
    }
}
