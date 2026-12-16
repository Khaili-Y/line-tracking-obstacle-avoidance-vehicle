// ESP32 循迹避障固件。USB 串口用于调试，Serial2 用于电机驱动。
#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "config.h"
#include "bsp/gray8.h"
#include "bsp/range_sensor.h"
#include "bsp/motor.h"
#include "bsp/battery.h"
#include "algo/line_pos.h"
#include "app/fsm.h"
#if USE_ULTRASONIC
#include <Preferences.h>
#include "app/avoid_log.h"
static AvoidLog g_avoid_log;
#endif
#if LINE_FOLLOW_ONLY
#include "app/run_log.h"
static RunLog g_run_log;
#endif

static Gray8       g_gray;
static RangeSensor g_range;
static Motor       g_motor;
static Battery     g_batt;
static Fsm         g_fsm;

static uint32_t g_last_us = 0;
static uint32_t g_cyc     = 0;
static bool     g_paused  = true;
static uint8_t  g_test_channel = 0xff;
static int16_t  g_test_pwm = 0;
static uint32_t g_test_until_ms = 0;
#if DEBUG_CMDS
static bool     g_manual  = false;
static bool     g_manual4 = false;
static int16_t  g_man_l   = 0;
static int16_t  g_man_r   = 0;
static int16_t  g_man4[4] = {0, 0, 0, 0};
static uint32_t g_man_ms  = 0;
static bool     g_tele    = true;
#define MANUAL_TIMEOUT_MS 3000
#endif

/* 可在线调的可调参数 */
static float g_kp     = KP_DEFAULT;
static float g_kd     = KD_DEFAULT;
static float g_v      = V_BASE_DEFAULT;
#if !USE_ULTRASONIC
static float g_shift  = AVOID_SHIFT_MM;
#endif
static float g_trim_l = MOTOR_TRIM_L;
static float g_trim_r = MOTOR_TRIM_R;

/* ---------------- 串口命令 ---------------- */
static char    g_buf[48];
static uint8_t g_len = 0;
static bool g_command_overflow = false;

static void applyParams() {
    g_fsm.tracker().setGains(g_kp, g_kd);
    g_fsm.tracker().setBaseSpeed(g_v);
#if !USE_ULTRASONIC
    g_fsm.avoider().setShiftMm(g_shift);
#endif
    g_motor.setTrim(g_trim_l, g_trim_r);
}

static void stopRun() {
    g_paused = true;
    g_test_channel = 0xff;
    g_test_pwm = 0;
#if DEBUG_CMDS
    g_manual = g_manual4 = false;
#endif
    g_motor.brake();
#if USE_ULTRASONIC
    g_avoid_log.save();
#endif
}

static void startRun() {
    stopRun();
    if (!g_gray.calibrated()) {
        Serial.println("# calibrate first: calw, then calb");
        return;
    }
    if (g_v <= 0.0f) {
        Serial.println("# set a positive speed before start");
        return;
    }
    g_fsm.reset();
    applyParams();
    g_paused = false;
    if (LINE_FOLLOW_PROFILE && !BOOT_RACE_START) {
        Serial.printf("# waiting for 2 s with at least %d black sensors\n", LINE_FOLLOW_START_BLACK_N);
    } else {
        Serial.println("# start: 2 s delay");
    }
}

/* ---------------- 调试命令（DEBUG_CMDS=1 才有） ---------------- */
#if DEBUG_CMDS
/* 返回 true 表示这一拍已经由手动模式输出，主循环不要再碰电机。
 * 必须有超时：`m` 之后如果串口断了或人手离开了，车不能一路跑下去。 */
static bool manualDrive() {
    if (!g_manual) return false;

    if (millis() - g_man_ms > MANUAL_TIMEOUT_MS) {
        stopRun();
        Serial.println("# manual timeout, brake");
        return true;              // 这一拍已经刹了，别再让状态机接手覆盖
    }

    if (g_manual4) g_motor.sendRaw4(g_man4[0], g_man4[1], g_man4[2], g_man4[3]);
    else           g_motor.set(g_man_l, g_man_r);
    return true;
}

static void manualArm(bool four) {
    stopRun();
    g_manual  = true;
    g_manual4 = four;
    g_man_ms  = millis();
}

static void dbgHelp() {
    Serial.println("# ---- debug cmds ----");
    Serial.println("# raw        8 路原始电平 + 归一化");
    Serial.println(USE_ULTRASONIC ? "# sonar      左右超声距离(mm, 9999=无有效回波)"
                                 : "# ir         左右红外(200=命中, 9999=无目标)");
    Serial.println("# batt       VBAT 引脚 mV / 电压 / comp 系数");
    Serial.println("# m L R      手动左右千分比, 3s 自动刹车");
    Serial.println("# mp A B C D 四路独立千分比, 用来对轮子/测极性, 3s 自动刹车");
    Serial.println("# test a 180 单轮点动, 1s 自动刹车, 方向补偿有效, 仅限架空");
    Serial.println("# moff       退出手动并刹车");
    Serial.println("# led        翻转板载 LED");
    Serial.println("# tele 0/1   关/开 10Hz 遥测");
    Serial.println("# save       把灰度标定写进 NVS");
}
#endif

#if USE_ULTRASONIC
static void printAvoidParams() {
    const auto& p = g_fsm.avoider().params;
    Serial.printf("# dist=%u mm warn=%.0f mm t1=%u gap=%u t2=%u t3=%u ms search=%u pwm\n",
                  p.dist, p.warningMm(), p.t1, p.gap, p.t2, p.t3, p.search);
}

static bool storeAvoidParams(bool write) {
    Preferences nvs;
    if (!nvs.begin("silk-avoid", !write)) return false;
    // 分开保存，避免旧版的 300 mm 设置覆盖前进找线版，换回旧版时也不影响原参数。
    const char* key = LINE_FORWARD ? "forward2" : "params2";
    auto& p = g_fsm.avoider().params;
    AvoidParams saved;
    bool ok = false;
    if (write) {
        ok = nvs.putBytes(key, &p, sizeof(p)) == sizeof(p);
    } else {
        if (nvs.getBytesLength(key) == sizeof(saved)) {
            ok = nvs.getBytes(key, &saved, sizeof(saved)) == sizeof(saved);
        } else if (!LINE_FORWARD) {
            // 升级前保存的五个 uint16_t 仍可读，新增的 gap 使用当前默认值。
            uint16_t old[5]{};
            ok = nvs.getBytes("params1", old, sizeof(old)) == sizeof(old);
            if (ok) {
                saved.dist = old[0];
                saved.t1 = old[1];
                saved.t2 = old[2];
                saved.t3 = old[3];
                saved.search = old[4];
            }
        }
        ok = ok && saved.valid();
        if (ok) p = saved;
    }
    nvs.end();
    return ok;
}

static bool avoidTuningAllowed() {
    if (g_paused && g_test_channel >= 4
#if DEBUG_CMDS
        && !g_manual
#endif
    ) return true;
    Serial.println("# stop before tuning avoidance");
    return false;
}

static bool tuneAvoid(const char* name, float value) {
    auto next = g_fsm.avoider().params;
    uint16_t* field = nullptr;
    if (!strcmp(name, "dist")) field = &next.dist;
    else if (!strcmp(name, "t1")) field = &next.t1;
    else if (!strcmp(name, "gap")) field = &next.gap;
    else if (!strcmp(name, "t2")) field = &next.t2;
    else if (!strcmp(name, "t3")) field = &next.t3;
    else if (!strcmp(name, "search")) field = &next.search;
    else return false;
    if (!avoidTuningAllowed()) return true;
    const bool integer = value >= 0 && value <= 3200 && value == floorf(value);
    if (integer) *field = uint16_t(value);
    if (!integer || !next.valid()) {
        Serial.println("# integers: dist 150..350, t1/t2 100..900, gap 0..300, t3 300..3200, search 25..150");
        return true;
    }
    g_fsm.avoider().params = next;
    printAvoidParams();
    return true;
}
#endif

static void execCmd(const char* s) {
    if (!strcmp(s, "calw")) {
        stopRun();
        g_gray.captureWhite();
        Serial.println("# white captured; put all 8 sensors on black and send calb");
    } else if (!strcmp(s, "calb")) {
        stopRun();
        g_gray.captureBlack();
        Serial.printf("# black captured, valid=%d\n", g_gray.calibrated() ? 1 : 0);
        if (g_gray.calibrated()) Serial.println("# send save to keep it after power off");
    } else if (!strcmp(s, "save")) {
        stopRun();
        if (g_gray.saveCal()) Serial.println("# calibration saved to NVS");
        else                  Serial.println("# nothing to save: calibrate first");
    } else if (!strcmp(s, "stop")) {
#if DEBUG_CMDS
        g_manual  = false;
        g_manual4 = false;
#endif
        stopRun();
        Serial.println("# stopped");
    } else if (!strcmp(s, "start")) {
        startRun();
    } else if (!strcmp(s, "get")) {
#if USE_ULTRASONIC
        printAvoidParams();
        Serial.printf("# kp=%.3f kd=%.3f v=%.3f cal=%d nvs=%d\n", g_kp, g_kd, g_v,
#else
        Serial.printf("# kp=%.3f kd=%.3f v=%.3f shift=%.1f cal=%d nvs=%d\n",
                      g_kp, g_kd, g_v, g_shift,
#endif
                      g_gray.calibrated() ? 1 : 0, g_gray.loadedFromNvs() ? 1 : 0);
        Serial.printf("# triml=%.3f trimr=%.3f pwm_cap=%d batt=%.2fV comp=%.3f\n",
                      g_trim_l, g_trim_r, MOTOR_MAX_PWM,
                      g_batt.volts(), g_batt.compScale());
        Serial.printf("# motor_tx=%d motor_rx=%d motor_baud=%d\n",
                      PIN_MOTOR_TX, PIN_MOTOR_RX, MOTOR_UART_BAUD);
#if LINE_FOLLOW_ONLY
        if (g_paused || g_fsm.finished() || g_fsm.state() == Fsm::ST_ARM) RunLog::print();
#endif
#if USE_ULTRASONIC
    } else if (!strcmp(s, "avoidlog")) {
        if (g_paused || g_fsm.finished() || g_fsm.state() == Fsm::ST_ARM) g_avoid_log.print();
        else Serial.println("# stop before reading avoidlog");
#if LINE_FORWARD
    } else if (!strcmp(s, "nearlog")) {
        if (g_paused || g_fsm.finished() || g_fsm.state() == Fsm::ST_ARM) g_avoid_log.print(true);
        else Serial.println("# stop before reading nearlog");
#endif
    } else if (!strcmp(s, "saveavoid")) {
        if (!avoidTuningAllowed()) return;
        Serial.println(storeAvoidParams(true) ? "# avoidance saved" : "# avoidance save failed");
    } else if (!strcmp(s, "resetavoid")) {
        if (!avoidTuningAllowed()) return;
        g_fsm.avoider().params = AvoidParams{};
        printAvoidParams();
        Serial.println("# defaults in RAM; saveavoid to keep");
#endif
#if DEBUG_CMDS
    } else if (!strncmp(s, "test ", 5)) {
        char channel, extra;
        int pwm;
        if (sscanf(s + 5, "%c %d %c", &channel, &pwm, &extra) != 2 ||
            channel < 'a' || channel > 'd' || pwm == 0 ||
            pwm < -MOTOR_MAX_PWM || pwm > MOTOR_MAX_PWM) {
            Serial.printf("# usage: test a|b|c|d pwm (-%d..%d, nonzero); raised wheels only\n",
                          MOTOR_MAX_PWM, MOTOR_MAX_PWM);
            return;
        }
        stopRun();
        g_test_channel = channel - 'a';
        g_test_pwm = pwm;
        g_test_until_ms = millis() + MOTOR_TEST_MS;
        Serial.printf("# test %c pwm=%d ms=%d\n", channel, pwm, MOTOR_TEST_MS);
#endif
    } else if (!strncmp(s, "set ", 4)) {
        char name[12], extra;
        float val;
        if (sscanf(s + 4, "%11s %f %c", name, &val, &extra) != 2 || !isfinite(val)) {
            Serial.println("# usage: set kp 2.5 | kd 0.025 | v 0.25");
            Serial.println("#        set triml 1.03 | trimr 0.97");
            return;
        }
#if USE_ULTRASONIC
        if (tuneAvoid(name, val)) return;
#endif
        if (!strcmp(name, "v")) {
            g_v = val = clampf(val, 0.0f, 1.0f);
            if (g_v == 0.0f) stopRun();
        } else if (!strcmp(name, "kp")) {
            g_kp = val = clampf(val, 0.0f, 20.0f);
        } else if (!strcmp(name, "kd")) {
            g_kd = val = clampf(val, 0.0f, 1.0f);
#if !USE_ULTRASONIC
        } else if (!strcmp(name, "shift")) {
            g_shift = val = clampf(val, 0.0f, 180.0f);
#endif
        } else if (!strcmp(name, "triml")) {
            g_trim_l = val = clampf(val, 0.70f, 1.30f);
        } else if (!strcmp(name, "trimr")) {
            g_trim_r = val = clampf(val, 0.70f, 1.30f);
        } else {
            Serial.println("# unknown key");
            return;
        }
        applyParams();
        Serial.printf("# %s=%.3f\n", name, val);

#if DEBUG_CMDS
    } else if (!strcmp(s, "help")) {
        dbgHelp();
    } else if (!strcmp(s, "raw")) {
        /* 判断依据：手挡某个探头，对应那一位应该翻。
         * 挡最左边却是 r7 在变 → GRAY_ADDR_SWAPPED / GRAY_REVERSED 配错。 */
        const uint16_t* r = g_gray.raw();
        const float*    n = g_gray.norm();
        Serial.print("# raw  ");
        for (uint8_t i = 0; i < GRAY_N; i++) Serial.printf("%u ", r[i]);
        Serial.print(" norm ");
        for (uint8_t i = 0; i < GRAY_N; i++) Serial.printf("%.0f ", n[i]);
        Serial.printf(" white=0x%02X black=0x%02X\n",
                      g_gray.whiteMask(), g_gray.blackMask());
    } else if (!strcmp(s, "ir") || (USE_ULTRASONIC && !strcmp(s, "sonar"))) {
        const float left = g_range.readMm(0), right = g_range.readMm(1);
#if USE_ULTRASONIC
        Serial.printf("# sonar L=%.0f R=%.0f (mm; 9999=no echo; trigger=%u; ready=%d)\n",
                      left, right, g_fsm.avoider().params.dist, g_range.ready());
#else
            Serial.printf("# ir L=%.0f R=%.0f  (hit=%d, none=%d)\n",
                          left, right, (int)IR_DETECT_MM, (int)IR_NO_TARGET);
#endif
    } else if (!strcmp(s, "batt")) {
#if BATT_SENSE_ENABLE
        g_batt.poll(millis());
        Serial.printf("# batt pin=%umV  volts=%.2fV  comp=%.3f  valid=%d low=%d\n",
                      (unsigned)g_batt.adcMv(), g_batt.volts(),
                      g_batt.compScale(), g_batt.valid() ? 1 : 0,
                      g_batt.low() ? 1 : 0);
        Serial.printf("#  T25: BATT_DIV_RATIO = Vbatt / %.3fV = ? (current %.1f)\n",
                      (float)g_batt.adcMv() * 0.001f, BATT_DIV_RATIO);
#else
        Serial.println("# batt sense disabled (BATT_SENSE_ENABLE=0)");
        Serial.println("#  没接分压点时 compScale() 恒为 1.0，补偿不生效");
#endif
    } else if (!strncmp(s, "m ", 2)) {
        int l = 0, r = 0;
        if (sscanf(s + 2, "%d %d", &l, &r) == 2) {
            g_man_l = clamp_i16(l, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
            g_man_r = clamp_i16(r, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
            manualArm(false);
            Serial.printf("# manual L=%d R=%d (auto brake in 3s)\n", g_man_l, g_man_r);
        } else {
            Serial.println("# usage: m 150 150");
        }
    } else if (!strncmp(s, "mp ", 3)) {
        int a = 0, b = 0, c = 0, d = 0;
        if (sscanf(s + 3, "%d %d %d %d", &a, &b, &c, &d) == 4) {
            g_man4[0] = clamp_i16(a, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
            g_man4[1] = clamp_i16(b, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
            g_man4[2] = clamp_i16(c, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
            g_man4[3] = clamp_i16(d, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
            manualArm(true);
            Serial.printf("# manual4 A=%d B=%d C=%d D=%d (auto brake in 3s)\n",
                          g_man4[0], g_man4[1], g_man4[2], g_man4[3]);
        } else {
            Serial.println("# usage: mp 20 0 0 0");
        }
    } else if (!strcmp(s, "moff")) {
        stopRun();
        Serial.println("# manual off, brake");
    } else if (!strcmp(s, "led")) {
        digitalWrite(PIN_LED, !digitalRead(PIN_LED));
        Serial.println("# led toggled");
    } else if (!strncmp(s, "tele", 4)) {
        int v = 1;
        if (sscanf(s + 4, "%d", &v) == 1) g_tele = (v != 0);
        Serial.printf("# telemetry %s\n", g_tele ? "on" : "off");
#endif
    } else {
        Serial.println("# cmd?");
    }
}

static void handleSerial() {
    while (Serial.available()) {
        const char c = Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            if (g_command_overflow) {
                Serial.println("# command too long");
            } else if (g_len > 0) {
                g_buf[g_len] = '\0';
                execCmd(g_buf);
            }
            g_len = 0;
            g_command_overflow = false;
        } else if (g_len < sizeof(g_buf) - 1) {
            g_buf[g_len++] = c;
        } else {
            g_command_overflow = true;
        }
    }
}

// 比赛档只响应消抖后的按下沿。倒计时中按下取消，行驶中按下停车。
static void handleButton() {
    static bool observed = false;
    static bool pressed = false;
    static uint32_t changed_ms = 0;
    const uint32_t now = millis();
    const bool low = digitalRead(PIN_BTN) == LOW;

    if (low != observed) {
        observed = low;
        changed_ms = now;
    }
    if (pressed == observed || now - changed_ms < 30) return;
    pressed = observed;
    if (!pressed) return;
#if DEBUG_CMDS
    if (g_manual) {
        stopRun();
        return;
    }
#endif
    if ((LINE_FOLLOW_PROFILE && !BOOT_RACE_START) || g_test_channel < 4) stopRun();
    else if (g_paused || g_fsm.finished()) startRun();
    else stopRun();
}

/* ---------------- 遥测（10 Hz） ---------------- */
static void telemetry(const LineInfo& li, float dL, float dR) {
    const char* state = g_test_channel < 4 ? "TEST" :
        (g_paused ? "STOP" : g_fsm.stateName());
#if DEBUG_CMDS
    if (g_manual) state = "MANUAL";
#endif
    Serial.printf("%lu,%s,%.1f,%d,%d,%u,%.0f,%.0f,%d,%d",
                  (unsigned long)millis(), state, li.pos_mm,
                  li.lost ? 1 : 0, li.all_black ? 1 : 0, (unsigned)li.active,
                  dL, dR, g_motor.lastLeft(), g_motor.lastRight());
    const uint16_t* raw = g_gray.raw();
    for (uint8_t i = 0; i < GRAY_N; i++) Serial.printf(",%u", raw[i]);
    Serial.printf(",%.2f\n", g_batt.volts());   // 末列：电池电压，未接时为 0.00
}

/* ---------------- 初始化 ---------------- */
void setup() {
    g_motor.begin();
    Serial.begin(115200);

#if IR_KIND == IR_KIND_ANALOG
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_IR_L, ADC_11db);
    analogSetPinAttenuation(PIN_IR_R, ADC_11db);
#endif

    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LOW);
    pinMode(PIN_BTN, INPUT_PULLUP);

    g_gray.begin();          // 内部会尝试从 NVS 恢复上次的标定
    g_range.begin();
    g_batt.begin();
    g_fsm.begin();
#if USE_ULTRASONIC
    Serial.println(storeAvoidParams(false) ? "# avoidance loaded" : "# avoidance defaults");
    Serial.println("# stop then set dist/t1/gap/t2/t3/search; saveavoid / resetavoid / avoidlog");
    printAvoidParams();
#endif
    applyParams();
    g_paused = BOOT_RACE_START || !LINE_FOLLOW_PROFILE || !g_gray.calibrated();

    Serial.println("# silk-car: start / stop / get; optional calw / calb / save");
#if LINE_FORWARD && USE_ULTRASONIC
    Serial.println("# line_forward_sonar: PD, line priority, BOOT start in 2 s (no stripe); BOOT again or stop to brake");
    Serial.println("# rolling start 34% on white or stripe; timed detour; nearlog: last saved obstacle run");
#elif LINE_FORWARD
    Serial.println("# line_forward: PD, continuous forward search; BOOT or stop to brake");
#endif
    if (LINE_FOLLOW_PROFILE && !BOOT_RACE_START) {
        Serial.printf("# %s: at least %d sensors on black for 2 s to auto-start; finish stripe or BOOT stops\n",
                      USE_ULTRASONIC ? "ultrasonic (clear path required)" : "line follow only",
                      LINE_FOLLOW_START_BLACK_N);
    }
    if (g_gray.loadedFromNvs()) {
        Serial.printf("# calibration loaded from NVS, white=0x%02X black=0x%02X\n",
                      g_gray.whiteMask(), g_gray.blackMask());
    } else {
        Serial.printf("# default gray mapping: black=%d white=%d\n",
                      GRAY_BLACK_LEVEL, 1 - GRAY_BLACK_LEVEL);
    }
    if (MOTOR_TRIM_L != 1.0f || MOTOR_TRIM_R != 1.0f) {
        Serial.printf("# trim active L=%.3f R=%.3f\n", MOTOR_TRIM_L, MOTOR_TRIM_R);
    }
    Serial.println("# ms,state,pos,lost,black,active,dl,dr,pwl,pwr,r0..r7,vbat");
#if DEBUG_CMDS
    dbgHelp();
#endif

    g_last_us = micros();
}

/* ---------------- 主循环 ---------------- */
void loop() {
    handleSerial();
    handleButton();
    g_batt.poll(millis());
#if USE_ULTRASONIC
    g_range.poll();
#endif

    /* GPIO2 只在 ARM 每 120 ms 翻转。扩展板的 LED3/LED4 直接指示电源。 */
    if (g_paused) {
        digitalWrite(PIN_LED, LOW);
    } else if (g_fsm.state() == Fsm::ST_ARM) {
        digitalWrite(PIN_LED, ((millis() / 120) & 1) ? HIGH : LOW);
    } else if (g_fsm.finished()) {
        digitalWrite(PIN_LED, HIGH);
    } else {
        digitalWrite(PIN_LED, LOW);
    }

    uint32_t now = micros();
    if ((now - g_last_us) < (uint32_t)CTRL_PERIOD_US) return;

    float dt = (float)(now - g_last_us) * 1e-6f;
    if (dt > 0.05f) dt = 0.05f;          /* 串口/标定阻塞后的异常大步长 */
    g_last_us = now;
    g_cyc++;

    /* --- 采样 --- */
    g_gray.scan();
    LineInfo line = lineAnalyze(g_gray.norm(), GRAY_PITCH_MM, GRAY_REVERSED != 0);
    float dL = g_range.readMm(0);
    float dR = g_range.readMm(1);

    /* --- 决策 --- */
#if DEBUG_CMDS
    const bool hand = manualDrive();
#else
    const bool hand = false;
#endif

    if (hand) {
        /* 手动模式已在 manualDrive() 里发出，这一拍不覆盖 */
    } else if (g_test_channel < 4) {
        if ((int32_t)(millis() - g_test_until_ms) >= 0) {
            stopRun();
            Serial.println("# test done");
        } else {
            g_motor.setWheel(g_test_channel, g_test_pwm);
        }
    } else if (g_paused || g_fsm.finished()) {
        g_motor.brake();
    } else {
#if LINE_FOLLOW_PROFILE
        const auto before = g_fsm.state();
#endif
        const Fsm::Cmd cmd = g_fsm.update(line, dL, dR, dt, g_range.ready());
        int16_t l = cmd.left;
        int16_t r = cmd.right;

        /* 电压补偿：电池掉压就等比放大占空比，把电机端电压拉回 BATT_REF_V
         * 的工况，让 V_AVOID 对应的真实车速不随电量漂移。
         * 分压点没接时 compScale() 恒为 1.0，这段等于空转。 */
        const float k = g_batt.compScale();
        if (k != 1.0f) {
            l = (int16_t)lroundf((float)l * k);
            r = (int16_t)lroundf((float)r * k);
        }
        const auto state = g_fsm.state();
        g_motor.set(l, r, g_fsm.trackingDrive(), USE_ULTRASONIC && state == Fsm::ST_AVOID);
#if LINE_FOLLOW_ONLY
        g_run_log.sample(before, g_fsm, line, g_motor, g_v);
#elif USE_ULTRASONIC
        g_avoid_log.sample(g_fsm, g_motor, line.black_mask, dL, dR);
        if (before != Fsm::ST_AVOID && state == Fsm::ST_AVOID) g_avoid_log.triggered();
        if (g_fsm.finished()) g_avoid_log.save();
#endif
    }

    /* --- 遥测 --- */
#if DEBUG_CMDS
    if (g_tele && g_cyc % 20 == 0) telemetry(line, dL, dR);
#else
    if (g_cyc % 20 == 0) telemetry(line, dL, dR);
#endif
}
