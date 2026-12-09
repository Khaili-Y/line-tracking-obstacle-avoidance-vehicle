#include "bsp/gray8.h"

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
}

void Gray8::scan() {
    for (uint8_t i = 0; i < GRAY_N; ++i) {
        raw_[i] = readChannel(i);
        norm_[i] = cal_valid_ && raw_[i] == ((black_ >> i) & 1) ? 1.0f : 0.0f;
    }
}

uint8_t Gray8::captureLevels(bool& stable) {
    uint8_t high[GRAY_N] = {};
    for (uint8_t sample = 0; sample < 8; ++sample) {
        for (uint8_t i = 0; i < GRAY_N; ++i) high[i] += readChannel(i);
        delay(2);
    }

    uint8_t levels = 0;
    stable = true;
    for (uint8_t i = 0; i < GRAY_N; ++i) {
        if (high[i] > 2 && high[i] < 6) stable = false;
        if (high[i] >= 6) levels |= 1u << i;
    }
    return levels;
}

void Gray8::captureWhite() {
    white_ = captureLevels(white_valid_);
    cal_valid_ = false;
}

void Gray8::captureBlack() {
    bool stable;
    black_ = captureLevels(stable);
    cal_valid_ = white_valid_ && stable && (white_ ^ black_) == (1u << GRAY_N) - 1;
}
