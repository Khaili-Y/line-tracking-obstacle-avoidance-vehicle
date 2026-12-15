#include "bsp/range_sensor.h"
#include "algo/pid.h"

#if USE_ULTRASONIC
namespace {
constexpr uint8_t trig_pins[] = {PIN_US_TRIG_L, PIN_US_TRIG_R};
constexpr uint8_t echo_pins[] = {PIN_IR_L, PIN_IR_R};
constexpr uint8_t idle = 2;
constexpr float mm_per_echo_us = 0.1713f;  // 约 20°C，声波走一个来回。
static_assert(2 * US_SLOT_US >= 200000UL, "HC-SR04 V2020 requires 200 ms per module");
static_assert(US_ECHO_TIMEOUT_US < US_SLOT_US, "Echo capture must finish before the next trigger");
}

void RangeSensor::begin() {
    for (uint8_t side = 0; side < 2; ++side) {
        pinMode(trig_pins[side], OUTPUT);
        digitalWrite(trig_pins[side], LOW);
        pinMode(echo_pins[side], INPUT_PULLDOWN);
    }
}

void ARDUINO_ISR_ATTR RangeSensor::echoInterrupt(void* context) {
    auto& sensor = *static_cast<RangeSensor*>(context);
    portENTER_CRITICAL_ISR(&sensor.lock_);
    if (sensor.active_ != idle && sensor.pulse_us_ == 0) {
        const uint32_t now = micros();
        if (digitalRead(echo_pins[sensor.active_]) == HIGH) {
            sensor.rise_us_ = now;
            sensor.saw_rise_ = true;
        } else if (sensor.saw_rise_) {
            const uint32_t elapsed = now - sensor.rise_us_;
            if (elapsed >= 100 && elapsed <= US_ECHO_TIMEOUT_US) sensor.pulse_us_ = elapsed;
            sensor.saw_rise_ = false;
        }
    }
    portEXIT_CRITICAL_ISR(&sensor.lock_);
}

void RangeSensor::poll() {
    const uint32_t now = micros();
    const uint32_t age = now - started_us_;
    portENTER_CRITICAL(&lock_);
    const uint8_t captured_side = active_;
    const uint32_t pulse = pulse_us_;
    const bool complete = captured_side != idle && (pulse != 0 || age >= US_ECHO_TIMEOUT_US);
    if (complete) active_ = idle;
    portEXIT_CRITICAL(&lock_);

    if (complete) {
        detachInterrupt(echo_pins[captured_side]);
        const float mm = pulse * mm_per_echo_us;
        // 仅在同一探头完成新测量时移位，5 ms 控制循环重复读取不算新回波。
        previous_[captured_side] = completed_[captured_side] &&
            now - sampled_us_[captured_side] < US_STALE_US ? distance_[captured_side] : IR_NO_TARGET;
        distance_[captured_side] = pulse > 0 && mm <= 4500.0f ? fmaxf(mm, 20.0f) : IR_NO_TARGET;
        sampled_us_[captured_side] = now;
        completed_[captured_side] = true;
    }

    if (started_ && age < US_SLOT_US) return;
    const uint8_t side = next_;
    next_ ^= 1;
    started_ = true;
    started_us_ = micros();
    if (digitalRead(echo_pins[side]) != LOW) {
        // 高电平尚未释放：跳过这个时隙，不把旧脉冲误当作本次测距。
        distance_[side] = IR_NO_TARGET;
        sampled_us_[side] = started_us_;
        completed_[side] = false;
        return;
    }

    portENTER_CRITICAL(&lock_);
    active_ = side;
    pulse_us_ = 0;
    saw_rise_ = false;
    portEXIT_CRITICAL(&lock_);
    attachInterruptArg(echo_pins[side], echoInterrupt, this, CHANGE);
    digitalWrite(trig_pins[side], HIGH);
    delayMicroseconds(12);
    digitalWrite(trig_pins[side], LOW);
}

float RangeSensor::readMm(uint8_t which) {
    return which < 2 && micros() - sampled_us_[which] < US_STALE_US ? distance_[which] : IR_NO_TARGET;
}

#else
void RangeSensor::poll() {}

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
#endif
