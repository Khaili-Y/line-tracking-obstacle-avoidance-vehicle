#pragma once
#include <Arduino.h>
#include "algo/line_pos.h"
#include "config.h"

// 8 路数字灰度，AD0/AD1/AD2 选址后读取单路 OUT。
class Gray8 {
public:
    void begin();
    void scan();
    const float* norm() const { return norm_; }
    const uint16_t* raw() const { return raw_; }

    void captureWhite();
    void captureBlack();
    bool calibrated() const { return cal_valid_; }

    /* 标定结果存 NVS：saveCal 之后每次上电 begin() 自动加载，
     * 不必每回都重标一遍。返回 true 表示这一次确实读到/写入了有效标定。 */
    bool saveCal();
    bool loadCal();
    bool loadedFromNvs() const { return loaded_nvs_; }

    uint8_t whiteMask() const { return white_; }
    uint8_t blackMask() const { return black_; }

private:
    static uint8_t readChannel(uint8_t channel);
    static uint8_t captureLevels(bool& stable);

    uint16_t raw_[GRAY_N] = {0};
    float norm_[GRAY_N] = {0};
    // 数字电平已在实车确认，无需每次上电重新做黑白标定。
    // 手动 calw 会暂时使映射无效，直到 calb 完成有效的新标定。
    uint8_t white_ = GRAY_BLACK_LEVEL ? 0 : (1u << GRAY_N) - 1;
    uint8_t black_ = GRAY_BLACK_LEVEL ? (1u << GRAY_N) - 1 : 0;
    bool white_valid_ = true;
    bool cal_valid_ = true;
    bool loaded_nvs_ = false;
};
