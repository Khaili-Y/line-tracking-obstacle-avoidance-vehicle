#include "algo/line_pos.h"
#include "config.h"

/* 重心法：
 *   20 mm 黑线在 10 mm 间距下一般覆盖 2~3 路，用黑度做权重取加权重心，
 *   比"找最黑那一路"分辨率高得多（相当于亚探头插值），直线段能到 ±2 mm。
 */
LineInfo lineAnalyze(const float* norm, float pitch_mm, bool reversed) {
    LineInfo r{};
    r.lost = true;

    float   sum_w  = 0.0f;
    float   sum_wx = 0.0f;
    uint8_t active_mask = 0;
    uint8_t nblack = 0;                    /* 压黑的探头数，用于起终点判定 */
    const float c  = (GRAY_N - 1) * 0.5f;  /* 阵列中心序号 3.5 */

    for (uint8_t i = 0; i < GRAY_N; i++) {
        float n = norm[i];
        if (n < 0.0f) n = 0.0f;
        if (n > 1.0f) n = 1.0f;

        if (n > ALLBLACK_MIN) {
            r.black_mask |= 1u << i;
            ++nblack;
        }

        if (n <= LINE_WEIGHT_MIN) continue;   /* 白底噪声不进重心 */

        float x = ((float)i - c) * pitch_mm;
        if (reversed) x = -x;

        sum_w  += n;
        sum_wx += n * x;
        ++r.active;
        active_mask |= 1u << i;
    }

    /* 起终点判定优先：整排压黑时重心没有意义。
     * 用"数够 N 路"而不是"8 路全部压黑"——终点线 20×500 与循迹线斜交，
     * 车斜着过线时两端可能各有一两路还没到；判太严会冲过线都不停车，
     * 直接丢掉 20 分停止分（规则要求车停住时车尾不越线）。 */
    r.all_black = (nblack >= FINISH_BLACK_N);
    if (r.all_black) {
        r.lost = false;
        return r;
    }

    if (sum_w < LOST_SUM_W) {   /* 有效黑度太少 → 线不在视场 */
        r.lost = true;
        return r;
    }

    const uint8_t group_starts = active_mask & ~(active_mask << 1);
    r.narrow = r.active <= 3 && __builtin_popcount(group_starts) == 1;
    r.lost   = false;

    if (LINE_FOLLOW_PROFILE && r.active == 3) {
        // 外缘相邻两路压黑时，对侧的单点不参与转向重心。起终点仍使用原始压黑记录。
        constexpr uint8_t left_edge = 0x03;
        constexpr uint8_t right_edge = 0xc0;
        uint8_t edge = 0;
        if ((active_mask & 0x0f) == left_edge && (r.black_mask & left_edge) == left_edge) {
            edge = left_edge;
        } else if ((active_mask & 0xf0) == right_edge && (r.black_mask & right_edge) == right_edge) {
            edge = right_edge;
        }
        if (edge) {
            const int stray = __builtin_ctz(active_mask ^ edge);
            const float weight = norm[stray] > 1.0f ? 1.0f : norm[stray];
            const float position = (stray - c) * pitch_mm;
            sum_wx -= weight * (reversed ? -position : position);
            sum_w -= weight;
        }
    }
    r.pos_mm = sum_wx / sum_w;
    return r;
}
