#pragma once
#include <stdint.h>
#include "config.h"
#include "algo/line_pos.h"

/* 避障：横向让位三段式
 *
 *   障碍在右 → 车向左让（offset 为正，控制目标变成 pos ≈ +shift_mm_）
 *   障碍在左 → 车向右让
 *
 *   SHIFT   灰度仍在视场内，靠偏移目标把车平移到线的一侧
 *   BLIND   线已出视场，短距直行通过障碍物（此时循迹无输入，只能开环）
 *   RECOVER 偏移拉回 0；若线还没找到，由 FSM 按 searchDir() 蛇形搜索
 */
class Avoider {
public:
    enum Phase : uint8_t { PH_NONE = 0, PH_SHIFT, PH_BLIND, PH_RECOVER, PH_TIMEOUT };

    void trigger(int8_t obstacle_side);      /* +1 障碍在右，-1 在左 */
    void cancel();
    void update(const LineInfo& line, float dt);

    bool  active()       const { return phase_ != PH_NONE; }
    Phase phase()        const { return phase_; }
    bool  straightMode() const { return phase_ == PH_BLIND; }
    bool  timedOut()     const { return phase_ == PH_TIMEOUT; }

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
    bool   rec_init_ = false;     /* RECOVER 首帧用实测位置初始化偏移 */
};
