#include "bsp/gray8.h"
#include "algo/pid.h"

/* =====================================================================
 * 地址选通：AD0/AD2 硬件交叉补偿（方案 A，已在 config.h 定稿）
 *
 * 模块侧编号：bit2 = AD2，bit1 = AD1，bit0 = AD0
 * 硬件实际连线：模块 AD2 → 板 AD0(PIN_GRAY_ADDR_BOARD_AD0)
 *               模块 AD1 → 板 AD1(PIN_GRAY_ADDR_BOARD_AD1)
 *               模块 AD0 → 板 AD2(PIN_GRAY_ADDR_BOARD_AD2)
 *
 * 所以：把"模块的 bit2"写到"板 AD0"的引脚上，把"模块的 bit0"写到"板 AD2"上。
 * ★ 不要以为是笔误去"改回一一对应"，一改就是二次反转，8 路全错位。
 *
 * 自检方法：让整排探头从白滑到黑，8 路原始值应单调连续变化；
 *          若出现 X1/X3 交替跳变，说明这里的交叉方向写反了。
 * ===================================================================== */
void Gray8::selectChannel(uint8_t idx) {
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD0, (idx >> 2) & 0x01);  /* 模块 AD2 */
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD1, (idx >> 1) & 0x01);  /* 模块 AD1 */
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD2, (idx >> 0) & 0x01);  /* 模块 AD0 */
}

void Gray8::begin() {
    pinMode(PIN_GRAY_ADDR_BOARD_AD0, OUTPUT);
    pinMode(PIN_GRAY_ADDR_BOARD_AD1, OUTPUT);
    pinMode(PIN_GRAY_ADDR_BOARD_AD2, OUTPUT);
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD0, LOW);
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD1, LOW);
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD2, LOW);
}

void Gray8::scan() {
    uint16_t rmin = 4095, rmax = 0;

    for (uint8_t i = 0; i < GRAY_N; i++) {
        selectChannel(i);
        delayMicroseconds(GRAY_SETTLE_US);

        uint32_t acc = 0;
        for (uint8_t k = 0; k < 2; k++) acc += (uint16_t)analogRead(PIN_GRAY_OUT);
        uint16_t v = (uint16_t)(acc >> 1);

        raw_[i] = v;
        if (v < rmin) rmin = v;
        if (v > rmax) rmax = v;
    }

    /* 未标定时用本行 min/max 做自动增益，台面上就能先跑起来 */
    const uint16_t* w = white_;
    const uint16_t* b = black_;
    uint16_t auto_w[GRAY_N], auto_b[GRAY_N];

    if (!cal_valid_) {
        uint16_t span = (rmax > rmin) ? (rmax - rmin) : 0;
        if (span < 300) {                        /* 整排同色 → 认作全白 */
            for (uint8_t i = 0; i < GRAY_N; i++) norm_[i] = 0.0f;
            return;
        }
        for (uint8_t i = 0; i < GRAY_N; i++) { auto_w[i] = rmax; auto_b[i] = rmin; }
        w = auto_w;
        b = auto_b;
    }

    for (uint8_t i = 0; i < GRAY_N; i++) {
        int den = (int)w[i] - (int)b[i];
        if (den == 0) { norm_[i] = 0.0f; continue; }
        float n = ((float)w[i] - (float)raw_[i]) / (float)den;
        norm_[i] = clampf(n, 0.0f, 1.0f);        /* 白→0，黑→1（与 den 符号无关） */
    }
}

void Gray8::captureWhite() {
    uint32_t acc[GRAY_N] = {0};
    for (uint8_t n = 0; n < 8; n++) {
        scan();
        for (uint8_t i = 0; i < GRAY_N; i++) acc[i] += raw_[i];
        delay(8);
    }
    for (uint8_t i = 0; i < GRAY_N; i++) white_[i] = (uint16_t)(acc[i] >> 3);
}

void Gray8::captureBlack() {
    uint32_t acc[GRAY_N] = {0};
    for (uint8_t n = 0; n < 8; n++) {
        scan();
        for (uint8_t i = 0; i < GRAY_N; i++) acc[i] += raw_[i];
        delay(8);
    }
    for (uint8_t i = 0; i < GRAY_N; i++) black_[i] = (uint16_t)(acc[i] >> 3);

    /* 校验：黑白差异太小的通道直接判标定失败，避免误用 */
    uint8_t bad = 0;
    for (uint8_t i = 0; i < GRAY_N; i++) {
        int d = (int)white_[i] - (int)black_[i];
        if (d < 0) d = -d;
        if (d < 200) bad++;
    }
    cal_valid_ = (bad == 0);
}
