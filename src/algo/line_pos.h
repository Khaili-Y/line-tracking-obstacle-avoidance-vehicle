#pragma once
#include <stdint.h>

#define GRAY_N 8

/* 灰度阵列的一次判决结果 */
struct LineInfo {
    float   pos_mm;     /* 黑线相对车中心的横向位置，>0 = 线在右侧 */
    bool    lost;       /* 全白 → 线不在视场内 */
    bool    all_black;  /* 全黑 → 起终点横线 / 大面积黑 */
    bool    narrow;     /* 1–3 个相邻探头看到一条窄线 */
    uint8_t active;     /* 超过线位权重阈值的原始探头数 */
    uint8_t black_mask; /* 各探头的压黑状态，用于识别起终点横线 */
};

/* norm : 8 路黑度，0 = 白，1 = 黑；pitch_mm：探头间距 */
LineInfo lineAnalyze(const float* norm, float pitch_mm, bool reversed);

// 给数字循迹选取离上一可信线位最近的窄黑区。原始位图仍用于起终点判定。
bool lineTrackingPosition(const LineInfo& line, float prior_mm, float pitch_mm, bool reversed, float& pos_mm);
bool lineIsSlightlyWide(const LineInfo& line, float prior_mm, float pitch_mm);
