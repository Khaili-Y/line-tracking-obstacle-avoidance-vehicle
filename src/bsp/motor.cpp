#include "bsp/motor.h"
#include "algo/pid.h"

static int16_t slew(int16_t current, int16_t target) {
    target = clamp_i16(target, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    return current + clamp_i16(target - current, -MOTOR_SLEW, MOTOR_SLEW);
}

void Motor::begin() {
    Serial2.begin(MOTOR_UART_BAUD, SERIAL_8N1, PIN_MOTOR_RX, PIN_MOTOR_TX);
    cur_l_ = cur_r_ = 0;
    sendFrame(true);
}

void Motor::sendFrame(bool force) {
    uint32_t now = millis();
    if (!force && now - last_frame_ms_ < MOTOR_FRAME_MS) return;

    const float left = cur_l_ / 1000.0f;
    const float right = cur_r_ / 1000.0f;
    Serial2.printf("$Car_Pwm:%.3f,%.3f,%.3f,%.3f!",
                   left * MOTOR_DIR_A, right * MOTOR_DIR_B,
                   left * MOTOR_DIR_C, right * MOTOR_DIR_D);
    last_frame_ms_ = now;
    last_frame_moving_ = cur_l_ != 0 || cur_r_ != 0;
}

void Motor::set(int16_t left, int16_t right) {
    if (left == 0 && right == 0) {
        brake();
        return;
    }
    cur_l_ = slew(cur_l_, left);
    cur_r_ = slew(cur_r_, right);
    sendFrame(false);
}

void Motor::brake() {
    cur_l_ = cur_r_ = 0;
    sendFrame(last_frame_moving_);
}
