/* =====================================================================
 * 循迹避障小车 —— 主程序
 *
 * 控制周期 5 ms（由 micros() 软定时，不在 ISR 里做 ADC：
 * 8 路灰度分时采样约 0.9 ms，放中断里会挤占 WiFi/BLE 与串口）
 *
 * 串口命令（115200）：
 *   calw            白底标定（车放白布上，静止）
 *   calb            黑线标定（车压在黑线上）
 *   set kp 9.0      改增益 / 速度 / 让位量，立即生效，不必重编译
 *   set kd 0.45
 *   set v 0.28
 *   set shift 95
 *   get             打印当前参数
 *   stop / start    暂停 / 重新开始
 * ===================================================================== */
#include <Arduino.h>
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
static bool     g_paused  = false;

/* 可在线调的可调参数 */
static float g_kp    = KP_DEFAULT;
static float g_kd    = KD_DEFAULT;
static float g_v     = V_BASE_DEFAULT;
static float g_shift = AVOID_SHIFT_MM;

/* ---------------- 串口命令 ---------------- */
static char    g_buf[48];
static uint8_t g_len = 0;

static void applyParams() {
    g_fsm.tracker().setGains(g_kp, g_kd);
    g_fsm.tracker().setBaseSpeed(g_v);
    g_fsm.avoider().setShiftMm(g_shift);
}

static void execCmd(char* s) {
    if (!strcmp(s, "calw")) {
        g_gray.captureWhite();
        g_motor.brake();
        Serial.println("# white captured");
    } else if (!strcmp(s, "calb")) {
        g_gray.captureBlack();
        g_motor.brake();
        Serial.printf("# black captured, valid=%d\n", g_gray.calibrated() ? 1 : 0);
    } else if (!strcmp(s, "stop")) {
        g_paused = true;
        g_motor.brake();
        Serial.println("# stopped");
    } else if (!strcmp(s, "start")) {
        g_paused = false;
        g_fsm.reset();
        applyParams();
        Serial.println("# start");
    } else if (!strcmp(s, "get")) {
        Serial.printf("# kp=%.2f kd=%.2f v=%.3f shift=%.1f cal=%d\n",
                      g_kp, g_kd, g_v, g_shift, g_gray.calibrated() ? 1 : 0);
    } else if (!strncmp(s, "set ", 4)) {
        char name[12];
        float val;
        if (sscanf(s + 4, "%11s %f", name, &val) == 2) {
            if      (!strcmp(name, "kp"))    g_kp = val;
            else if (!strcmp(name, "kd"))    g_kd = val;
            else if (!strcmp(name, "v"))     g_v = val;
            else if (!strcmp(name, "shift")) g_shift = val;
            else { Serial.println("# unknown key"); return; }
            applyParams();
            Serial.printf("# %s=%.3f\n", name, val);
        } else {
            Serial.println("# usage: set kp 9.0");
        }
    } else {
        Serial.println("# cmd?");
    }
}

static void handleSerial() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            g_buf[g_len] = '\0';
            if (g_len > 0) execCmd(g_buf);
            g_len = 0;
        } else if (g_len < sizeof(g_buf) - 1) {
            g_buf[g_len++] = c;
        }
    }
}

/* ---------------- 遥测（10 Hz） ---------------- */
static void telemetry(const LineInfo& li, float dL, float dR) {
    Serial.printf("%lu,%s,%.1f,%d,%d,%u,%.0f,%.0f,%d,%d",
                  (unsigned long)millis(), g_fsm.stateName(), li.pos_mm,
                  li.lost ? 1 : 0, li.all_black ? 1 : 0, (unsigned)li.active,
                  dL, dR, g_motor.lastLeft(), g_motor.lastRight());
    const uint16_t* raw = g_gray.raw();
    for (uint8_t i = 0; i < GRAY_N; i++) Serial.printf(",%u", raw[i]);
    Serial.println();
}

/* ---------------- 初始化 ---------------- */
void setup() {
    Serial.begin(115200);
    delay(150);

    analogReadResolution(12);
    analogSetPinAttenuation(PIN_GRAY_OUT, ADC_11db);
#if IR_KIND == IR_KIND_ANALOG
    analogSetPinAttenuation(PIN_IR_L, ADC_11db);
    analogSetPinAttenuation(PIN_IR_R, ADC_11db);
#endif

    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LOW);
    pinMode(PIN_BTN, INPUT_PULLUP);

    g_gray.begin();
    g_range.begin();
    g_motor.begin();
    g_fsm.begin();
    applyParams();

    Serial.println("# silk-car ready. calw / calb / get / set kp 9.0");

    /* ★T03 保护性提醒：灰度 OUT 未确认分压时不报错，但先把话说清楚 */
#if !GRAY_OUT_DIVIDER_OK
    Serial.println("# !! ADC 前未确认 10k/20k 分压 —— 若模块 5V 直出，先分压再上电");
#endif

    /* ★T18 首次使用必须按此顺序标定，否则黑白判反（车见白就跑）：
     *   1) 车整台放白布/瓷砖上，静止   → 输入 calw
     *   2) 车压住黑线（8 路都能看到黑）→ 输入 calb，回显 valid=1 才算成功
     *   3) 输入 get 确认 cal=1
     *   标定值只存在 RAM 里，掉电丢失；每次上电都要重标一次。 */
    Serial.println("# ms,state,pos,lost,black,active,dl,dr,pwl,pwr,r0..r7");

    g_last_us = micros();
}

/* ---------------- 主循环 ---------------- */
void loop() {
    handleSerial();

    /* 等待期闪灯，提示还没开始跑 */
    if (g_fsm.state() == Fsm::ST_ARM) {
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
    Fsm::Cmd cmd;
    if (g_paused) {
        cmd.left = cmd.right = 0;
    } else {
        cmd = g_fsm.update(line, dL, dR, dt);
    }

    /* --- 输出 --- */
    if (g_fsm.finished()) g_motor.brake();
    else                  g_motor.set(cmd.left, cmd.right);

    /* --- 遥测 --- */
    if (g_cyc % 20 == 0) telemetry(line, dL, dR);
}
