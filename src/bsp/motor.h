#pragma once
#include <Arduino.h>
#include "config.h"

// 四路串口电机驱动。set() 的单位是有符号的 PWM 千分比。
class Motor {
public:
    void begin();
    void set(int16_t left, int16_t right, bool compensate_deadzone = false, bool timed_turn = false);
    void setWheel(uint8_t channel, int16_t pwm);
    void brake();

    /* 四路独立输出，绕过左右绑定、trim 和斜率，直接用 A/B/C/D 原始千分比发一帧。
     * 只给调试用：确认哪个口对应哪个轮子、哪个轮子的正负反了。
     * 内部按 MOTOR_MAX_PWM 限幅，不乘 MOTOR_DIR_*，也不更新 lastLeft/lastRight。 */
    void sendRaw4(int16_t a, int16_t b, int16_t c, int16_t d);

    /* 左右差速修正。乘在单侧命令上，1.00 = 不修正，限 0.70~1.30。
     * 只影响行进中的比例，停车不受影响。 */
    void setTrim(float left, float right);

    int16_t lastLeft()  const { return pwm_l_; }
    int16_t lastRight() const { return pwm_r_; }
    // 最近一次实际发给驱动板的左右指令，与尚未到发帧时间的 PWM 区分。
    int16_t sentLeft()  const { return sent_l_; }
    int16_t sentRight() const { return sent_r_; }
    float   trimLeft()  const { return trim_l_; }
    float   trimRight() const { return trim_r_; }
    uint32_t frames()   const { return frames_; }   // 已发出的帧数，用来判断链路有没有在发

private:
    void sendFrame(bool force);

    int16_t  cur_l_ = 0;
    int16_t  cur_r_ = 0;
    int16_t  pwm_l_ = 0;
    int16_t  pwm_r_ = 0;
    int16_t  sent_l_ = 0;
    int16_t  sent_r_ = 0;
    float    trim_l_ = MOTOR_TRIM_L;
    float    trim_r_ = MOTOR_TRIM_R;
    uint32_t frames_ = 0;
    uint32_t last_frame_ms_ = 0;
    bool last_frame_moving_ = false;
    uint8_t output_mask_ = 0x0f;
};
