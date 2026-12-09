#include "algo/line_pos.h"
#include "config.h"

/* 重心法：
 *   20 mm 黑线在 10 mm 间距下一般覆盖 2~3 路，用黑度做权重取加权重心，
 *   比"找最黑那一路"分辨率高得多（相当于亚探头插值），直线段能到 ±2 mm。
 */
LineInfo lineAnalyze(const float* norm, float pitch_mm, bool reversed) {
    LineInfo r;
    r.pos_mm    = 0.0f;
    r.lost      = true;
    r.all_black = false;
    r.active    = 0;
    r.black_mask = 0;

    float   sum_w  = 0.0f;
    float   sum_wx = 0.0f;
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
        r.active++;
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

    r.lost   = false;
    r.pos_mm = sum_wx / sum_w;
    return r;
}
