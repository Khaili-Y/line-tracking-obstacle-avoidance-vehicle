// ESP32 循迹避障固件。USB 串口用于调试，Serial2 用于电机驱动。
#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "config.h"
#include "bsp/gray8.h"
#include "bsp/range_sensor.h"
#include "bsp/motor.h"
#include "algo/line_pos.h"
#include "app/fsm.h"

static Gray8       g_gray;
static RangeSensor g_range;
static Motor       g_motor;
static Fsm         g_fsm;

static uint32_t g_last_us = 0;
static uint32_t g_cyc     = 0;
static bool     g_paused  = true;

/* 可在线调的可调参数 */
static float g_kp    = KP_DEFAULT;
static float g_kd    = KD_DEFAULT;
static float g_v     = V_BASE_DEFAULT;
static float g_shift = AVOID_SHIFT_MM;

/* ---------------- 串口命令 ---------------- */
static char    g_buf[48];
static uint8_t g_len = 0;
static bool g_command_overflow = false;

static void applyParams() {
    g_fsm.tracker().setGains(g_kp, g_kd);
    g_fsm.tracker().setBaseSpeed(g_v);
    g_fsm.avoider().setShiftMm(g_shift);
}

static void stopRun() {
    g_paused = true;
    g_motor.brake();
}

static void startRun() {
    if (!g_gray.calibrated()) {
        Serial.println("# calibrate first: calw, then calb");
        return;
    }
    if (g_v <= 0.0f) {
        Serial.println("# set a positive speed before start");
        return;
    }
    g_motor.brake();
    g_fsm.reset();
    applyParams();
    g_paused = false;
    Serial.println("# start: 2 s delay");
}

static void execCmd(const char* s) {
    if (!strcmp(s, "calw")) {
        stopRun();
        g_gray.captureWhite();
        Serial.println("# white captured; place all 8 sensors over black and send calb");
    } else if (!strcmp(s, "calb")) {
        stopRun();
        g_gray.captureBlack();
        Serial.printf("# black captured, valid=%d\n", g_gray.calibrated() ? 1 : 0);
    } else if (!strcmp(s, "stop")) {
        stopRun();
        Serial.println("# stopped");
    } else if (!strcmp(s, "start")) {
        startRun();
    } else if (!strcmp(s, "get")) {
        Serial.printf("# kp=%.3f kd=%.3f v=%.3f shift=%.1f cal=%d pwm_cap=%.3f\n",
                      g_kp, g_kd, g_v, g_shift, g_gray.calibrated() ? 1 : 0,
                      MOTOR_MAX_PWM / 1000.0f);
    } else if (!strncmp(s, "set ", 4)) {
        char name[12], extra;
        float val;
        if (sscanf(s + 4, "%11s %f %c", name, &val, &extra) != 2 || !isfinite(val)) {
            Serial.println("# usage: set kp 2.5 | set kd 0.025 | set v 0.50 | set shift 108.5");
            return;
        }
        if (!strcmp(name, "v")) {
            g_v = val = clampf(val, 0.0f, 1.0f);
            if (g_v == 0.0f) stopRun();
        } else if (!strcmp(name, "kp")) {
            g_kp = val = clampf(val, 0.0f, 20.0f);
        } else if (!strcmp(name, "kd")) {
            g_kd = val = clampf(val, 0.0f, 1.0f);
        } else if (!strcmp(name, "shift")) {
            g_shift = val = clampf(val, 0.0f, 180.0f);
        } else {
            Serial.println("# unknown key");
            return;
        }
        applyParams();
        Serial.printf("# %s=%.3f\n", name, val);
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

// BOOT 短按启停。USB 拔下后，只要 ESP32 保持供电，标定可继续使用。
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
    if (g_paused || g_fsm.finished()) startRun();
    else stopRun();
}

/* ---------------- 遥测（10 Hz） ---------------- */
static void telemetry(const LineInfo& li, float dL, float dR) {
    Serial.printf("%lu,%s,%.1f,%d,%d,%u,%.0f,%.0f,%d,%d",
                  (unsigned long)millis(), g_paused ? "STOP" : g_fsm.stateName(), li.pos_mm,
                  li.lost ? 1 : 0, li.all_black ? 1 : 0, (unsigned)li.active,
                  dL, dR, g_motor.lastLeft(), g_motor.lastRight());
    const uint16_t* raw = g_gray.raw();
    for (uint8_t i = 0; i < GRAY_N; i++) Serial.printf(",%u", raw[i]);
    Serial.println();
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

    g_gray.begin();
    g_range.begin();
    g_fsm.begin();
    applyParams();

    Serial.println("# silk-car stopped. calw / calb / start / stop / get");
    Serial.println("# ms,state,pos,lost,black,active,dl,dr,pwl,pwr,r0..r7");

    g_last_us = micros();
}

/* ---------------- 主循环 ---------------- */
void loop() {
    handleSerial();
    handleButton();

    /* 等待期闪灯，提示还没开始跑 */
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
    if (g_paused || g_fsm.finished()) {
        g_motor.brake();
    } else {
        const Fsm::Cmd cmd = g_fsm.update(line, dL, dR, dt);
        g_motor.set(cmd.left, cmd.right);
    }

    /* --- 遥测 --- */
    if (g_cyc % 20 == 0) telemetry(line, dL, dR);
}
