#pragma once
#include <stdint.h>
#include "config.h"
#include "algo/line_pos.h"

#if USE_ULTRASONIC
// 超声版锁定避障方向，用灰度检查转出效果并提前捕获回到视场内的主线。
class Avoider {
public:
    enum Phase : uint8_t { PH_NONE, PH_OUT, PH_DIAGONAL, PH_ALIGN, PH_PASS, PH_SEEK, PH_TIMEOUT, PH_NO_SHIFT };
    AvoidParams params;
    void trigger(int8_t obstacle_side, const LineInfo& line, bool returning_bend = false,
                 bool close_entry = false);
    void cancel();
    void update(const LineInfo& line, float dt, bool sonar_clear = false);
    void resetRecoveryConfirmation();
    Phase phase() const { return phase_; }
    const char* phaseName() const;
    bool timedOut() const { return phase_ == PH_TIMEOUT || phase_ == PH_NO_SHIFT; }
    bool active() const { return phase_ != PH_NONE; }
    int side() const { return side_; }
#if LINE_FORWARD
    bool initialTurn() const { return phase_ == PH_OUT && elapsed_ms_ < 200; }
    bool bendDiagonal() const { return phase_ == PH_DIAGONAL && returning_bend_; }
    bool bendPass() const { return phase_ == PH_PASS && returning_bend_; }
    bool waitingForClearance() const {
        return bendPass() && elapsed_ms_ < 700.0f &&
               clear_path_ms_ < US_STALE_US / 1000.0f;
    }
    // 首读已贴近或黑线在让位侧，先减小前冲，防止车头擦到内角。
    bool tightDeparture() const {
        return phase_ == PH_OUT && elapsed_ms_ < 350 &&
               (close_entry_ || entry_position_mm_ <= -GRAY_PITCH_MM);
    }
#endif
    int steer() const;  // 正值为右转，负值为左转。
private:
    Phase phase_ = PH_NONE;
    int side_ = 0;
    float elapsed_ms_ = 0;
    float seek_ms_ = 0;
    float last_mm_ = 0;
    float white_ms_ = 0;
    bool saw_edge_ = false;
    bool started_centered_ = false;
    bool started_off_line_ = false;
    float clear_exit_ms_ = 0;
#if LINE_FORWARD
    float entry_position_mm_ = 0;
    bool returning_bend_ = false;
    bool bend_timed_ = false;
    bool close_entry_ = false;
    float clear_path_ms_ = 0;
    float extra_pass_ms_ = 0;
    uint8_t centered_frames_ = 0;
    float previous_center_mm_ = 0;
#endif
    float turn_scale_ = 1, pass_scale_ = 1;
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
