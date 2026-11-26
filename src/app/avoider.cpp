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
    rec_init_ = false;
}

void Avoider::cancel() {
    phase_  = PH_NONE;
    offset_ = 0.0f;
    t_ = t_total_ = 0.0f;
    rec_init_ = false;
}

float Avoider::speedScale() const {
    switch (phase_) {
        case PH_SHIFT:   return 0.75f;
        case PH_BLIND:   return 0.65f;
        case PH_RECOVER: return 0.55f;
        default:         return 1.00f;
    }
}

void Avoider::update(float dL, float dR, const LineInfo& line, float dt) {
    if (!active()) return;

    float dtms = dt * 1000.0f;
    t_       += dtms;
    t_total_ += dtms;

    /* 超时兜底：卡住就交回给 FSM 的丢线搜索，避免死等 */
    if (t_total_ > AVOID_TIMEOUT_MS) { cancel(); return; }

    /* 障碍侧的距离：判断是否已经开过去 */
    float d_obst = (side_ > 0) ? dR : dL;
    /* 让位方向与障碍侧相反：障碍在右(+1) → offset 取正 → 车向左 */
    float target = (float)side_ * shift_mm_;

    switch (phase_) {
        case PH_SHIFT:
            offset_ = moveToward(offset_, target, AVOID_SHIFT_RATE * dt);

            /* 线跑出视场了 → 后面只能开环 */
            if (line.lost) {
                phase_ = PH_BLIND;
                t_ = 0.0f;
                break;
            }
            /* 障碍物已经落到车后（或足够远）→ 直接回线 */
            if (d_obst > IR_CLEAR_MM && t_ > (float)AVOID_BLIND_MIN_MS) {
                phase_ = PH_RECOVER;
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

        case PH_RECOVER:
            /* 线还没找到时不拉偏移（拉了也没用），交给 FSM 搜索 */
            if (!line.lost) {
                /* 关键：首帧把偏移设成实测位置，令误差 e = 0，
                 * 避免"刚抓回线就被要求再横移 95mm"的剧烈甩头 */
                if (!rec_init_) {
                    offset_   = line.pos_mm;
                    rec_init_ = true;
                }
                offset_ = moveToward(offset_, 0.0f, AVOID_SHIFT_RATE * dt);
                if (fabsf(offset_) < 6.0f && fabsf(line.pos_mm) < 25.0f) {
                    offset_ = 0.0f;
                    phase_  = PH_NONE;
                }
            }
            break;

        default:
            break;
    }
}
