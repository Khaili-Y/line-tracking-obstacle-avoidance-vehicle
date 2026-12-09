#include "bsp/battery.h"
#include "algo/pid.h"

void Battery::begin() {
#if BATT_SENSE_ENABLE
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_VBAT, ADC_11db);
    pinMode(PIN_VBAT, INPUT);
#endif
    last_ms_ = 0;
    poll(millis());
}

void Battery::poll(uint32_t now_ms) {
#if BATT_SENSE_ENABLE
    if (now_ms - last_ms_ < BATT_PERIOD_MS) return;
    last_ms_ = now_ms;

    /* analogReadMilliVolts 走的是芯片出厂校准曲线，比手算 adc*3.3/4095 准，
     * 而且在 ADC1 上是有效的。GPIO35 属于 ADC1，可以用。 */
    adc_mv_ = analogReadMilliVolts(PIN_VBAT);

    const float v = (float)adc_mv_ * 0.001f * BATT_DIV_RATIO;
    valid_ = (v >= BATT_VALID_MIN && v <= BATT_VALID_MAX);
    v_     = v;
#else
    (void)now_ms;
    adc_mv_ = 0;
    v_      = 0.0f;
    valid_  = false;
#endif
}

float Battery::compScale() const {
    if (!valid_ || v_ < 0.05f) return 1.0f;   // 没有可信读数就不动输出
    return clampf(BATT_REF_V / v_, BATT_COMP_MIN, BATT_COMP_MAX);
}
