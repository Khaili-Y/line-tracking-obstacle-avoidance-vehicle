#include "algo/line_pos.h"
#include "config.h"
#include <math.h>

/* 重心法：
 *   20 mm 黑线在 10 mm 间距下一般覆盖 2~3 路，用黑度做权重取加权重心，
 *   数字采样的重心仍是离散值，外缘的单路和双路组合通常相差半个探头间距。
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

bool lineTrackingPosition(const LineInfo& line, float prior_mm, float pitch_mm, bool reversed, float& pos_mm) {
    if (line.lost || line.all_black) return false;
    if (line.narrow) {
        pos_mm = line.pos_mm;
        return true;
    }

    float best_score = 3.0f * pitch_mm;
    float next_score = best_score;
    float best_pos = 0.0f;
    uint8_t i = 0;
    while (i < GRAY_N) {
        if (!(line.black_mask & (1u << i))) {
            ++i;
            continue;
        }
        const uint8_t first = i;
        while (i < GRAY_N && (line.black_mask & (1u << i))) ++i;
        const uint8_t width = i - first;
        // 单条斜切主线可连续覆盖四路。仍须通过下方与上一可信线位的距离检查。
        const bool single_four = LINE_FOLLOW_PROFILE && width == 4 &&
                                 line.active == 4 && __builtin_popcount(line.black_mask) == 4;
        if (width > 3 && !single_four) continue;

        const float center = (first + i - GRAY_N) * 0.5f * pitch_mm;
        const float position = reversed ? -center : center;
        const float distance = fabsf(position - prior_mm);
        if (distance > 1.25f * pitch_mm) continue;
        const float score = distance - (width - 1) * 0.125f * pitch_mm;
        if (score < best_score) {
            next_score = best_score;
            best_score = score;
            best_pos = position;
        } else if (score < next_score) {
            next_score = score;
        }
    }

    if (next_score - best_score < 0.20f * pitch_mm) return false;
    pos_mm = best_pos;
    return true;
}

bool lineIsSlightlyWide(const LineInfo& line, float prior_mm, float pitch_mm) {
    const uint8_t mask = line.black_mask;
    const uint8_t groups = mask & ~(mask << 1);
    return __builtin_popcount(mask) == 4 && __builtin_popcount(groups) == 1 &&
           fabsf(line.pos_mm - prior_mm) <= 1.5f * pitch_mm;
}
