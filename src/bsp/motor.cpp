#include "bsp/motor.h"
#include "algo/pid.h"

/* 引脚表：每侧两台电机并联（前+后同时给同样的信号） */
static const uint8_t kPinA[4] = { PIN_M_FL_A, PIN_M_RL_A, PIN_M_FR_A, PIN_M_RR_A };
static const uint8_t kPinB[4] = { PIN_M_FL_B, PIN_M_RL_B, PIN_M_FR_B, PIN_M_RR_B };

void Motor::begin() {
    for (uint8_t i = 0; i < 4; i++) {
        ledcSetup(i, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttachPin(kPinA[i], i);
        ledcWrite(i, 0);

#if MOTOR_WIRING == MOTOR_WIRING_LOCKED_ANTIPHASE
        ledcSetup(4 + i, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttachPin(kPinB[i], 4 + i);
        ledcWrite(4 + i, 0);
#else
        pinMode(kPinB[i], OUTPUT);
        digitalWrite(kPinB[i], MOTOR_DIR_ACTIVE_HIGH ? LOW : HIGH);
#endif
    }
    cur_l_ = cur_r_ = 0;
}

/* 把一路"目标值"落到两个引脚上，并做死区 + 软启动 */
void Motor::applySide(uint8_t side, int16_t v) {
    v = clamp_i16(v, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);

    /* N20 起动死区：占空比太低电机不转，直接给到最小可转值 */
    if (v > 0 && v < MOTOR_DEADZONE)  v =  MOTOR_DEADZONE;
    if (v < 0 && v > -MOTOR_DEADZONE) v = -MOTOR_DEADZONE;

    /* 软启动：每周期最多变化 MOTOR_SLEW，4 台堵转 2.7A，冲击要压住 */
    int16_t* cur = (side == 0) ? &cur_l_ : &cur_r_;
    int delta = (int)v - (int)(*cur);
    if (delta >  MOTOR_SLEW) delta =  MOTOR_SLEW;
    if (delta < -MOTOR_SLEW) delta = -MOTOR_SLEW;
    *cur = (int16_t)((int)(*cur) + delta);
    int16_t out = *cur;

    uint8_t i0 = (side == 0) ? 0 : 2;   /* 左侧 = 0/1，右侧 = 2/3 */

    for (uint8_t k = 0; k < 2; k++) {
        uint8_t i = i0 + k;

#if MOTOR_WIRING == MOTOR_WIRING_LOCKED_ANTIPHASE
        /* 双 PWM 反相：A 出正转占空比，B 出反转占空比 */
        int a = (out > 0) ?  out : 0;
        int b = (out < 0) ? -out : 0;
        ledcWrite(i,     (uint32_t)a);
        ledcWrite(4 + i, (uint32_t)b);
#else
        /* PWM + DIR
         * ★T15 若某侧 cmd>0 时反而后退，就是这里的极性反了：
         *       改 config.h 的 MOTOR_DIR_ACTIVE_HIGH，或对调该电机两根线。
         *       四轮都要单独验证，别只试一个。 */
        int mag = (out >= 0) ? out : -out;
        bool fwd = (out >= 0);
        ledcWrite(i, (uint32_t)mag);
        bool level = MOTOR_DIR_ACTIVE_HIGH ? fwd : !fwd;
        digitalWrite(kPinB[i], level ? HIGH : LOW);
#endif
    }
}

void Motor::set(int16_t left, int16_t right) {
    applySide(0, left);
    applySide(1, right);
}

void Motor::brake() {
    cur_l_ = cur_r_ = 0;
    for (uint8_t i = 0; i < 4; i++) {
        ledcWrite(i, 0);
#if MOTOR_WIRING == MOTOR_WIRING_LOCKED_ANTIPHASE
        ledcWrite(4 + i, 0);
#else
        digitalWrite(kPinB[i], MOTOR_DIR_ACTIVE_HIGH ? LOW : HIGH);
#endif
    }
}
