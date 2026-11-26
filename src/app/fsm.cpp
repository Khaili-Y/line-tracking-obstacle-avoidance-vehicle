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
    lost_ms_ = lost_search_ms_ = avoid_cd_ms_ = 0.0f;
    last_pos_ = 0.0f;
    black_cnt_ = 0;
    obst_cnt_  = 0;
    obstacle_armed_ = true;
}

const char* Fsm::stateName() const {
    switch (st_) {
        case ST_ARM:    return "ARM";
        case ST_TRACK:  return "TRACK";
        case ST_AVOID:  return "AVOID";
        case ST_LOST:   return "LOST";
        case ST_FINISH: return "FINISH";
        default:        return "?";
    }
}

/* 固定偏置差速转向：dir > 0 右转（左轮快） */
Fsm::Cmd Fsm::searchSteer(float dir, float v) {
    int base  = (int)(v * (float)MOTOR_MAX_DUTY);
    int steer = (int)(dir >= 0.0f ? (float)SEARCH_STEER : -(float)SEARCH_STEER);

    Cmd c;
    c.left  = clamp_i16(base + steer, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);
    c.right = clamp_i16(base - steer, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);
    return c;
}

Fsm::Cmd Fsm::update(const LineInfo& line, float dL, float dR, float dt) {
    float dtms = dt * 1000.0f;

    switch (st_) {

    /* ---------------- 上电等待：车停在起始线上，别急 ---------------- */
    case ST_ARM: {
        if (millis() - boot_ms_ >= (uint32_t)ARM_WAIT_MS) {
            st_ = ST_TRACK;
            run_ms_ = 0.0f;
        }
        return { 0, 0 };
    }

    /* ---------------- 正常循迹 ---------------- */
    case ST_TRACK: {
        run_ms_ += dtms;
        if (!line.lost) last_pos_ = line.pos_mm;

        /* 终点：起终点是 500mm 横线，8 路同时压黑 */
        black_cnt_ = line.all_black ? (uint8_t)(black_cnt_ + 1) : 0;
        if (black_cnt_ >= ALLBLACK_HOLD && run_ms_ > (float)FINISH_GUARD_MS) {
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

        /* 两侧同时触发且读数相近 → 判不出障碍在哪一侧。
         * 此时盲目让位比不让更危险，改为降速保持循迹，等一侧出现明确信号。 */
        bool ambiguous = (dL < IR_TRIGGER_MM) && (dR < IR_TRIGGER_MM) &&
                         (fabsf(dL - dR) < 60.0f);

        if (ambiguous) {
            return trk_.step(line.pos_mm, 0.0f, 0.60f, dt);
        }

        if (obstacle_armed_ && avoid_cd_ms_ <= 0.0f && obst_cnt_ >= IR_CONFIRM_CNT) {
            int8_t side = (dL < dR) ? -1 : +1;   /* 近的一侧就是障碍侧 */
            avo_.trigger(side);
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
        avo_.update(dL, dR, line, dt);
        if (!line.lost) last_pos_ = line.pos_mm;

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
    case ST_FINISH:
    default:
        return { 0, 0 };
    }
}
