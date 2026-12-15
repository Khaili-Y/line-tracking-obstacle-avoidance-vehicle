#pragma once
#include <stdint.h>
#include "config.h"
#include "algo/line_pos.h"

#if USE_ULTRASONIC
// 先制动，再用两段等向相反的原地转向完成让位。通过障碍后才允许灰度接管。
class Avoider {
public:
    enum Phase : uint8_t { PH_NONE, PH_BRAKE, PH_PIVOT, PH_CLEAR, PH_DIAGONAL,
                           PH_ALIGN, PH_PASS, PH_SEEK, PH_TIMEOUT };
    AvoidParams params;
    void trigger(int8_t obstacle_side);
    void cancel();
    void update(const LineInfo& line, float dt, bool front_clear);
    void resetRecoveryConfirmation();
    Phase phase() const { return phase_; }
    bool turningOut() const { return phase_ == PH_BRAKE || phase_ == PH_PIVOT || waitingClear(); }
    bool waitingClear() const { return phase_ == PH_CLEAR; }
    bool braking() const {
        return phase_ == PH_BRAKE || waitingClear() ||
               ((phase_ == PH_ALIGN || phase_ == PH_PASS) && elapsed_ms_ < US_CHANGE_MS);
    }
    const char* phaseName() const;
    bool timedOut() const { return phase_ == PH_TIMEOUT; }
    bool active() const { return phase_ != PH_NONE; }
    bool primarySeek() const { return phase_ == PH_SEEK && !candidate_ && !retry_; }
    int side() const { return side_; }
    int steer() const;
private:
    Phase phase_ = PH_NONE;
    int side_ = 0;
    float elapsed_ms_ = 0;
    float seek_ms_ = 0;
    float last_mm_ = 0;
    uint8_t frames_ = 0;
    bool candidate_ = false;
    bool retry_ = false;
};
#else
/* 红外避障：横向让位三段式
 *
 *   障碍在右 → 车向左让（offset 为正，控制目标变成 pos ≈ +shift_mm_）
 *   障碍在左 → 车向右让
 *
 *   SHIFT   灰度仍在视场内，靠偏移目标把车平移到线的一侧
 *   BLIND   线已出视场，短距直行通过障碍物（此时循迹无输入，只能开环）
 *   RECOVER 确认主线后把偏移拉回 0；确认前由 FSM 按 searchDir() 搜索
 */
class Avoider {
public:
    enum Phase : uint8_t { PH_NONE = 0, PH_SHIFT, PH_BLIND, PH_RECOVER, PH_TIMEOUT };

    void trigger(int8_t obstacle_side);      /* +1 障碍在右，-1 在左 */
    void cancel();
    void resetRecoveryConfirmation() { recovery_frames_ = 0; }
    void update(const LineInfo& line, float dt);

    bool  active()       const { return phase_ != PH_NONE; }
    Phase phase()        const { return phase_; }
    bool  straightMode() const { return phase_ == PH_BLIND; }
    bool  timedOut()     const { return phase_ == PH_TIMEOUT; }
    bool  searchingForLine() const {
        return phase_ == PH_RECOVER && recovery_frames_ < AVOID_RECOVER_CONFIRM_FRAMES;
    }

    float offsetMm()   const { return offset_; }
    float speedScale() const;
    /* 线在哪一侧：障碍在右(+1) → 车被让到线左边 → 线在车的右侧 → 搜索方向 +1 */
    float searchDir()  const { return (float)side_; }

    void  setShiftMm(float v) { shift_mm_ = v; }

private:
    Phase  phase_    = PH_NONE;
    int8_t side_     = 0;
    float  t_        = 0.0f;      /* 当前相位时间 ms */
    float  t_total_  = 0.0f;
    float  offset_   = 0.0f;
    float  shift_mm_ = AVOID_SHIFT_MM;
    uint8_t recovery_frames_ = 0;
    float recovery_pos_mm_ = 0.0f;
};
#endif
