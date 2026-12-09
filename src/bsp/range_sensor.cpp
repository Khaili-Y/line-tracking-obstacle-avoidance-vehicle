#include "bsp/range_sensor.h"
#include "algo/pid.h"

void RangeSensor::begin() {
#if IR_KIND == IR_KIND_ANALOG
    pinMode(PIN_IR_L, INPUT);
    pinMode(PIN_IR_R, INPUT);
#else
    pinMode(PIN_IR_L, INPUT_PULLUP);
    pinMode(PIN_IR_R, INPUT_PULLUP);
#endif
}

/* ADC 计数 → 毫米：查表 + 线性插值。
 * 表是倒数型曲线（近处电压高），所以按 ADC 递减方向插值。 */
float RangeSensor::lutToMm(uint16_t adc) const {
    if (adc >= IR_LUT_ADC[0]) return (float)IR_LUT_MM[0] * 0.6f;   /* 饱和，极近 */
    if (adc <= IR_LUT_ADC[IR_LUT_SIZE - 1]) return (float)IR_LUT_MM[IR_LUT_SIZE - 1];

    for (uint8_t i = 0; i < IR_LUT_SIZE - 1; i++) {
        uint16_t a0 = IR_LUT_ADC[i];      /* 大 ADC */
        uint16_t a1 = IR_LUT_ADC[i + 1];  /* 小 ADC */
        if (adc <= a0 && adc >= a1) {
            float t = (float)(a0 - adc) / (float)(a0 - a1);
            return (float)IR_LUT_MM[i] + t * ((float)IR_LUT_MM[i + 1] - (float)IR_LUT_MM[i]);
        }
    }
    return IR_NO_TARGET;
}

float RangeSensor::readMm(uint8_t which) {
    uint8_t pin = (which == 0) ? PIN_IR_L : PIN_IR_R;

#if IR_KIND == IR_KIND_ANALOG
    const float raw_mm = lutToMm((uint16_t)analogRead(pin));
    if (filt_[which] < 0.0f || raw_mm >= IR_NO_TARGET) {
        filt_[which] = raw_mm;
    } else {
        filt_[which] += 0.35f * (raw_mm - filt_[which]);
    }
    return filt_[which];
#else
    // 数字红外只报告检测状态，连续命中由循迹状态机确认。
    const bool hit = digitalRead(pin) == (IR_DIGITAL_ACTIVE_LOW ? LOW : HIGH);
    return hit ? IR_DETECT_MM : IR_NO_TARGET;
#endif
}
