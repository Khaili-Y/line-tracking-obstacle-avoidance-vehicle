#include "bsp/gray8.h"
#include <Preferences.h>

/* AD0 与 AD2 在 6 芯排线两端交叉：拓展板丝印按 AD0-AD1-AD2 印，
 * 而灰度模块是 AD2-AD1-AD0，所以地址位要用 GRAY_ADDR_SWAPPED 对调。
 * 交叉只在固件这一层处理，接线和板子都不要动，否则会二次反转。 */
uint8_t Gray8::readChannel(uint8_t channel) {
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD0, (channel >> (GRAY_ADDR_SWAPPED ? 2 : 0)) & 1);
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD1, (channel >> 1) & 1);
    digitalWrite(PIN_GRAY_ADDR_BOARD_AD2, (channel >> (GRAY_ADDR_SWAPPED ? 0 : 2)) & 1);
    delayMicroseconds(GRAY_SETTLE_US);
    return digitalRead(PIN_GRAY_OUT) == HIGH;
}

void Gray8::begin() {
    pinMode(PIN_GRAY_ADDR_BOARD_AD0, OUTPUT);
    pinMode(PIN_GRAY_ADDR_BOARD_AD1, OUTPUT);
    pinMode(PIN_GRAY_ADDR_BOARD_AD2, OUTPUT);
    pinMode(PIN_GRAY_OUT, INPUT);
    loadCal();          // 有有效 NVS 时恢复；没有则继续使用黑1白0的默认映射。
}

void Gray8::scan() {
    for (uint8_t i = 0; i < GRAY_N; ++i) {
        raw_[i] = readChannel(i);
        // 与黑标定时的电平一致就算"压线"，数字量没有中间态可做插值。
        norm_[i] = (cal_valid_ && raw_[i] == ((black_ >> i) & 1)) ? 1.0f : 0.0f;
    }
}

uint8_t Gray8::captureLevels(bool& stable) {
    uint8_t  high[GRAY_N] = {};
    for (uint8_t sample = 0; sample < 8; ++sample) {
        for (uint8_t i = 0; i < GRAY_N; ++i) high[i] += readChannel(i);
        delay(2);
    }

    uint8_t levels = 0;
    stable = true;
    for (uint8_t i = 0; i < GRAY_N; ++i) {
        // 8 次里有一半上下跳变，说明这个探头正卡在门限上，标定不可信。
        if (high[i] > 2 && high[i] < 6) stable = false;
        if (high[i] >= 6) levels |= 1u << i;
    }
    return levels;
}

void Gray8::captureWhite() {
    white_ = captureLevels(white_valid_);
    cal_valid_ = false;
    loaded_nvs_ = false;
}

void Gray8::captureBlack() {
    bool stable;
    black_ = captureLevels(stable);
    // 白黑两张位图必须完全互补，否则说明有一次是在半遮半挡的状态下采的。
    cal_valid_ = white_valid_ && stable && (white_ ^ black_) == (1u << GRAY_N) - 1;
}

bool Gray8::saveCal() {
    if (!cal_valid_) return false;

    Preferences p;
    if (!p.begin(GRAY_NVS_NAMESPACE, false)) return false;
    p.putUShort("magic", GRAY_NVS_MAGIC);
    p.putUChar("white", white_);
    p.putUChar("black", black_);
    p.putBool("valid", true);
    p.end();
    loaded_nvs_ = true;   // NVS 里现在有一份与当前状态一致的标定
    return true;
}

bool Gray8::loadCal() {
    Preferences p;
    if (!p.begin(GRAY_NVS_NAMESPACE, true)) return false;

    const uint16_t magic = p.getUShort("magic", 0);
    const uint8_t  w     = p.getUChar("white", 0);
    const uint8_t  b     = p.getUChar("black", 0);
    const bool     v     = p.getBool("valid", false);
    p.end();

    // magic 对不上 = 这块板从没存过或换过键名；位图不互补 = 数据损坏。
    if (magic != GRAY_NVS_MAGIC || !v) return false;
    if ((uint8_t)(w ^ b) != (uint8_t)((1u << GRAY_N) - 1)) return false;

    white_ = w;
    black_ = b;
    white_valid_ = true;
    cal_valid_   = true;
    loaded_nvs_  = true;
    return true;
}
