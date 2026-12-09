#include <assert.h>
#include <stdio.h>
#include <Preferences.h>

#include "bsp/gray8.h"

static uint8_t pins[64] = {};
static uint8_t levels = 0;
static bool noisy = false;
static unsigned reads = 0;

void pinMode(uint8_t, int) {}
void digitalWrite(uint8_t pin, int value) { pins[pin] = value; }
int digitalRead(uint8_t pin) {
    assert(pin == PIN_GRAY_OUT);
    const unsigned sample = reads++ / GRAY_N;
    if (noisy) return sample & 1;
    // The bench cable connects ESP32 GPIO25/26/27 to mux address bits 2/1/0.
    const unsigned channel = (pins[25] << 2) | (pins[26] << 1) | pins[27];
    return (levels >> channel) & 1;
}
void delay(unsigned long) {}
void delayMicroseconds(unsigned int) {}

static void checkLevels(Gray8& gray, uint8_t value, bool black) {
    levels = value;
    gray.scan();
    for (unsigned i = 0; i < GRAY_N; ++i) {
        assert(gray.raw()[i] == ((value >> i) & 1));
        assert(gray.norm()[i] == (black ? 1.0f : 0.0f));
    }
}

int main() {
    Gray8 defaults;
    defaults.begin();
    assert(defaults.calibrated());
    checkLevels(defaults, 0x00, false);
    checkLevels(defaults, 0xff, true);
    puts("PASS: power-up mapping recognizes white=0 and black=1 without calibration");

    // Manual calibration remains usable for the opposite sensor polarity.
    levels = 0xff;
    defaults.captureWhite();
    assert(!defaults.calibrated());
    defaults.scan();
    for (unsigned i = 0; i < GRAY_N; ++i) assert(defaults.norm()[i] == 0.0f);
    levels = 0;
    defaults.captureBlack();
    assert(defaults.calibrated());
    checkLevels(defaults, 0xff, false);
    checkLevels(defaults, 0x00, true);
    puts("PASS: optional manual calibration invalidates then replaces the mapping");

    assert(defaults.saveCal());
    Gray8 restored;
    restored.begin();
    assert(restored.calibrated() && restored.loadedFromNvs());
    checkLevels(restored, 0xff, false);
    checkLevels(restored, 0, true);
    mockNvs()[GRAY_NVS_NAMESPACE]["black"] = 0xff; // Corrupt the saved complementary pair.
    Gray8 fallback;
    fallback.begin();
    assert(fallback.calibrated() && !fallback.loadedFromNvs());
    checkLevels(fallback, 0, false);
    checkLevels(fallback, 0xff, true);
    mockNvs().clear();
    puts("PASS: valid NVS overrides the default; invalid NVS preserves black=1/white=0");

    Gray8 incomplete;
    levels = 0;
    incomplete.captureWhite();
    levels = 0xf7;
    incomplete.captureBlack();
    assert(!incomplete.calibrated());
    puts("PASS: manual calibration rejects a channel with identical black/white levels");

    Gray8 unstable;
    noisy = true;
    reads = 0;
    unstable.captureWhite();
    noisy = false;
    levels = 0xff;
    unstable.captureBlack();
    assert(!unstable.calibrated());
    puts("PASS: noisy manual calibration remains invalid");
    return 0;
}
