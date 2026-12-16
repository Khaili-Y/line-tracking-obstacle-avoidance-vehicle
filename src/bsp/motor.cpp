#include "bsp/motor.h"
#include "algo/pid.h"
#include <math.h>

/* 总占空比软限流（T26）。四台 N20 堵转合计约 2.7A，单块驱动板能否承载还没实测，
 * 所以给 |L|+|R| 设一道天花板，超了就等比削两侧，两侧比例保持不变。
 *
 * 注意不能写 abs()：Arduino 里那是宏，对带副作用的表达式会求值两次。 */
static void applySumLimit(int16_t& l, int16_t& r) {
    const int il  = (l < 0) ? -(int)l : (int)l;
    const int ir  = (r < 0) ? -(int)r : (int)r;
    const int sum = il + ir;
    if (sum > MOTOR_SUM_MAX && sum > 0) {
        l = (int16_t)((int)l * MOTOR_SUM_MAX / sum);
        r = (int16_t)((int)r * MOTOR_SUM_MAX / sum);
    }
}

/* 差速修正（T28）。必须是乘法，且必须放在 slew 的限幅之前：
 * 它修的是机械偏差（电机座不平行导致的直行跑偏），乘完再被 MOTOR_MAX_PWM
 * 收顶才是该侧的真实上限。若先限幅再乘，修正量会被顶出界削掉，白做。 */
static int16_t trimSide(int16_t v, float k) {
    const float f = (float)v * k;
    return (int16_t)lroundf(f);
}

static int16_t mapDeadzone(int16_t pwm) {
    const int magnitude = pwm < 0 ? -pwm : pwm;
    if (magnitude == 0 || magnitude >= LINE_FOLLOW_MOTOR_MAP_END_PWM) return pwm;
    const int end = LINE_FOLLOW_MOTOR_MAP_END_PWM;
    const int start = LINE_FOLLOW_MOTOR_START_PWM;
    const int mapped = start + (magnitude * (end - start) + end / 2) / end;
    return static_cast<int16_t>(pwm < 0 ? -mapped : mapped);
}

static int16_t slew(int16_t current, int16_t target) {
    target = clamp_i16(target, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    // 入弯降速及急弯切入反转时快速响应，同向加速仍按原斜率避免猛冲。
    const bool decel_or_reverse = (current > 0 && target < current) ||
                                  (current < 0 && target > current);
    const int step = decel_or_reverse ? RACE_DECEL_STEP : MOTOR_SLEW;
    return current + clamp_i16(target - current, -step, step);
}

static int16_t slewTrack(int16_t current, int16_t target, int16_t sent, int step) {
    target = clamp_i16(target, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    // 等实际发出零 PWM 再切换方向，避免死区映射把正负起转指令直接相接。
    if (current == 0 && sent * target < 0) return 0;
    if (current * target < 0) target = 0;
    return current + clamp_i16(target - current, -step, step);
}

void Motor::begin() {
    // 只发不收：驱动板 TX 是 5V TTL，接进 ESP32 会倒灌。
    Serial2.begin(MOTOR_UART_BAUD, SERIAL_8N1, PIN_MOTOR_RX, PIN_MOTOR_TX);
    cur_l_ = cur_r_ = pwm_l_ = pwm_r_ = 0;
    sendFrame(true);
}

void Motor::setTrim(float left, float right) {
    trim_l_ = clampf(left,  0.70f, 1.30f);
    trim_r_ = clampf(right, 0.70f, 1.30f);
}

void Motor::sendFrame(bool force) {
    const uint32_t now = millis();
    if (!force && now - last_frame_ms_ < MOTOR_FRAME_MS) return;

    // 留给驱动板的是 ±1.0 的比例，和 MOTOR_MAX_PWM 的千分比是线性对应关系。
    const float left  = pwm_l_ / 1000.0f;
    const float right = pwm_r_ / 1000.0f;
    const float a = (output_mask_ & 0x01) ? left * MOTOR_DIR_A : 0.0f;
    const float b = (output_mask_ & 0x02) ? right * MOTOR_DIR_B : 0.0f;
    const float c = (output_mask_ & 0x04) ? left * MOTOR_DIR_C : 0.0f;
    const float d = (output_mask_ & 0x08) ? right * MOTOR_DIR_D : 0.0f;
    Serial2.printf("$Car_Pwm:%.3f,%.3f,%.3f,%.3f!",
                   a, b, c, d);
    last_frame_ms_ = now;
    last_frame_moving_ = a != 0 || b != 0 || c != 0 || d != 0;
    sent_l_ = pwm_l_;
    sent_r_ = pwm_r_;
    ++frames_;
}

void Motor::set(int16_t left, int16_t right, bool compensate_deadzone, bool timed_turn) {
    output_mask_ = 0x0f;
    if (left == 0 && right == 0) {
        brake();
        return;
    }

    left  = trimSide(left,  trim_l_);
    right = trimSide(right, trim_r_);
    applySumLimit(left, right);
    if (compensate_deadzone) {
        // 两轮共用同一步进，回正和轻度反修时优先消除原差速。反转目标仍用急弯斜率。
        const int diff = cur_l_ - cur_r_;
        const int target_diff = left - right;
        const bool releasing = left >= 0 && right >= 0 &&
            ((diff > 0 && target_diff < diff) || (diff < 0 && target_diff > diff));
        const int turn_step = LINE_FORWARD && (target_diff >= 120 || target_diff <= -120)
            ? LINE_FORWARD_TURN_SLEW : LINE_FOLLOW_TURN_SLEW;
        const bool tight = LINE_FORWARD && left * right < 0;
        const int step = tight ? LINE_FORWARD_REVERSE_SLEW :
                         (releasing ? LINE_FOLLOW_RETURN_SLEW : turn_step);
        cur_l_ = slewTrack(cur_l_, left, sent_l_, step);
        cur_r_ = slewTrack(cur_r_, right, sent_r_, step);
        // 用斜率限制后的逻辑值判断是否已起步。反转仍须跨过电机死区。
        const bool cruising = cur_l_ >= LINE_FOLLOW_CRUISE_PWM || cur_r_ >= LINE_FOLLOW_CRUISE_PWM;
        pwm_l_ = cruising && cur_l_ > 0 ? cur_l_ : mapDeadzone(cur_l_);
        pwm_r_ = cruising && cur_r_ > 0 ? cur_r_ : mapDeadzone(cur_r_);
        applySumLimit(pwm_l_, pwm_r_);
    } else if (timed_turn) {
#if LINE_FORWARD && USE_ULTRASONIC
        // 绕障与当前转弯反向时立即撤掉旧差速，不再缓慢地朝障碍物转。
        // 反转仍经 slewTrack 等到串口实际发出过零帧。
        if (left * right < 0 && (cur_l_ - cur_r_) * (left - right) < 0) {
            const int16_t slower = cur_l_ < cur_r_ ? cur_l_ : cur_r_;
            cur_l_ = cur_r_ = slower > 0 ? slower : 0;
        }
#endif
        // 定时绕障的两侧用同一斜率，避免内轮升速比外轮降速慢，吃掉回正时间。
        const int step = LINE_FORWARD ? LINE_FORWARD_TURN_SLEW : LINE_FOLLOW_TURN_SLEW;
        pwm_l_ = cur_l_ = slewTrack(cur_l_, left, sent_l_, step);
        pwm_r_ = cur_r_ = slewTrack(cur_r_, right, sent_r_, step);
    } else {
        pwm_l_ = cur_l_ = slew(cur_l_, left);
        pwm_r_ = cur_r_ = slew(cur_r_, right);
    }
    sendFrame(false);
}

void Motor::sendRaw4(int16_t a, int16_t b, int16_t c, int16_t d) {
    /* 和小车正常发帧共用同一个节流窗口。手动调试是 5ms 一拍地调进来，
     * 不节流会把 115200 的串口灌满（一帧约 40 字节，40 字节要 3.5ms）。 */
    const uint32_t now = millis();
    if (now - last_frame_ms_ < MOTOR_FRAME_MS) return;

    a = clamp_i16(a, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    b = clamp_i16(b, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    c = clamp_i16(c, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    d = clamp_i16(d, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    Serial2.printf("$Car_Pwm:%.3f,%.3f,%.3f,%.3f!",
                   a / 1000.0f, b / 1000.0f, c / 1000.0f, d / 1000.0f);
    last_frame_ms_ = now;
    last_frame_moving_ = a != 0 || b != 0 || c != 0 || d != 0;
    ++frames_;
}

void Motor::setWheel(uint8_t channel, int16_t pwm) {
    if (channel >= 4 || pwm == 0) {
        brake();
        return;
    }
    output_mask_ = 1u << channel;
    pwm_l_ = cur_l_ = slew(cur_l_, channel % 2 == 0 ? pwm : 0);
    pwm_r_ = cur_r_ = slew(cur_r_, channel % 2 == 1 ? pwm : 0);
    sendFrame(false);
}

void Motor::brake() {
    cur_l_ = cur_r_ = pwm_l_ = pwm_r_ = 0;
    output_mask_ = 0x0f;
    sendFrame(last_frame_moving_);
}
