#include <math.h>
#include <stdio.h>

#include "app/fsm.h"

static uint32_t clock_ms = 0;
static unsigned failures = 0;

uint32_t millis() { return clock_ms; }

static void check(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("  FAIL: %s\n", message);
    }
}

static LineInfo analyze(uint8_t mask) {
    float samples[GRAY_N];
    for (uint8_t i = 0; i < GRAY_N; ++i) samples[i] = (mask >> i) & 1;
    return lineAnalyze(samples, GRAY_PITCH_MM, false);
}

static Fsm::Cmd tick(Fsm& fsm, uint8_t mask,
                     float left = IR_NO_TARGET, float right = IR_NO_TARGET) {
    clock_ms += CTRL_PERIOD_US / 1000;
    return fsm.update(analyze(mask), left, right, CTRL_PERIOD_US * 1e-6f);
}

static void enterStart(Fsm& fsm) {
    fsm.reset();
    clock_ms += ARM_WAIT_MS;
    tick(fsm, 0);
    check(fsm.state() == Fsm::ST_START, "arming must enter START");
}

static void enterTrack(Fsm& fsm) {
    enterStart(fsm);
    for (unsigned i = 0; i < ALLBLACK_HOLD; ++i) tick(fsm, 0xff);
    check(fsm.state() == Fsm::ST_START_CLEAR, "start stripe must be recognized");
    for (unsigned i = 0; i < 600 && fsm.state() != Fsm::ST_TRACK; ++i)
        tick(fsm, 0x18);
    check(fsm.state() == Fsm::ST_TRACK, "clearing the start must enter TRACK");
}

// Project a 20 mm stripe onto the eight probes while the car moves forward.
// The ordinary 20 mm track meets the finish at y=0 and ends there.
static uint8_t stripeMask(float y, float angle, bool start) {
    const float radians = angle * 3.14159265f / 180.0f;
    uint8_t mask = 0;
    for (uint8_t i = 0; i < GRAY_N; ++i) {
        const float x = (i - 3.5f) * GRAY_PITCH_MM;
        const bool stripe = fabsf(x * cosf(radians) - y * sinf(radians)) <= 10.0f;
        const bool track = fabsf(x) <= 10.0f && (start ? y >= 0.0f : y <= 0.0f);
        if (stripe || track) mask |= 1u << i;
    }
    return mask;
}

static void diagonalFinish() {
    const float angles[] = {-90, -75, -60, -45, -30, 30, 45, 60, 75, 90};
    const float speeds[] = {100, 200, 300, 400};
    for (float angle : angles) {
        for (float speed : speeds) {
            Fsm fsm;
            enterTrack(fsm);
            fsm.tracker().setBaseSpeed(speed / ESTIMATED_MAX_MMPS);
            const float radians = fabsf(angle) * 3.14159265f / 180.0f;
            const float extent = (35.0f * cosf(radians) + 10.0f) / sinf(radians) + 5.0f;
            Fsm::Cmd cmd = {0, 0};
            for (float y = -extent; y <= extent && !fsm.finished();
                 y += speed * CTRL_PERIOD_US * 1e-6f) {
                cmd = tick(fsm, stripeMask(y, angle, false));
            }
            if (!fsm.finished())
                printf("  Missed finish: angle=%.0f deg, speed=%.0f mm/s\n", angle, speed);
            check(fsm.finished(), "a diagonal finish must stop the car");
            check(cmd.left == 0 && cmd.right == 0, "the finish command must be zero");
        }
    }
}

static void diagonalStart() {
    const float angles[] = {-60, -45, -30, 30, 45, 60};
    const float speeds[] = {100, 200};
    for (float angle : angles) {
        for (float speed : speeds) {
            Fsm fsm;
            enterStart(fsm);
            fsm.tracker().setBaseSpeed(speed / ESTIMATED_MAX_MMPS);
            const float radians = fabsf(angle) * 3.14159265f / 180.0f;
            const float extent = (35.0f * cosf(radians) + 10.0f) / sinf(radians) + 5.0f;
            for (float y = -extent; y <= extent && fsm.state() == Fsm::ST_START;
                 y += speed * CTRL_PERIOD_US * 1e-6f)
                tick(fsm, stripeMask(y, angle, true));
            if (fsm.state() != Fsm::ST_START_CLEAR)
                printf("  Missed start: angle=%.0f deg, speed=%.0f mm/s, state=%s\n",
                       angle, speed, fsm.stateName());
            check(fsm.state() == Fsm::ST_START_CLEAR, "diagonal start detection must remain available");
        }
    }
}

static void broadFinishAndNoise() {
    Fsm broad;
    enterTrack(broad);
    for (unsigned i = 1; i < ALLBLACK_HOLD; ++i) {
        tick(broad, 0xff);
        check(!broad.finished(), "a broad stripe must satisfy the confirmation count");
    }
    const Fsm::Cmd cmd = tick(broad, 0xff);
    check(broad.finished() && cmd.left == 0 && cmd.right == 0,
          "confirmed broad stripe must stop immediately");

    Fsm noise;
    enterTrack(noise);
    tick(noise, 0xff);
    for (unsigned i = 0; i < 150; ++i) tick(noise, 0x18);
    check(!noise.finished(), "one broad noise frame must not become a finish");
}

static void ordinaryCurves() {
    Fsm narrow;
    enterTrack(narrow);
    const uint8_t narrow_masks[] = {0x07, 0x0e, 0x1c, 0x38, 0x70, 0xe0};
    for (uint8_t mask : narrow_masks)
        for (unsigned i = 0; i < 6; ++i) tick(narrow, mask);
    check(!narrow.finished(), "a narrow line sweeping the array must not look like a finish");

    Fsm wide;
    enterTrack(wide);
    const uint8_t wide_masks[] = {0x0f, 0x1e, 0x3c, 0x78, 0xf0, 0x78, 0x3c, 0x1e};
    for (uint8_t mask : wide_masks)
        for (unsigned i = 0; i < 4; ++i) tick(wide, mask);
    check(!wide.finished(), "a contiguous wide curve must not accumulate into a finish");
}

static void staleHistory() {
    Fsm expired;
    enterTrack(expired);
    for (unsigned i = 0; i < ALLBLACK_HOLD; ++i) tick(expired, 0x1b);
    for (unsigned i = 0; i < STRIPE_SWEEP_MS / 5 + 10; ++i) tick(expired, 0x18);
    for (unsigned i = 0; i < ALLBLACK_HOLD; ++i) tick(expired, 0xd8);
    check(!expired.finished(), "expired stripe histories must not combine");

    Fsm gap;
    enterTrack(gap);
    for (unsigned i = 0; i < ALLBLACK_HOLD; ++i) tick(gap, 0x1b);
    tick(gap, 0);
    for (unsigned i = 0; i < ALLBLACK_HOLD; ++i) tick(gap, 0xd8);
    check(!gap.finished(), "a white gap must clear the stripe history");
}

static void stoppingPaths() {
    Fsm blocked;
    enterTrack(blocked);
    Fsm::Cmd cmd = {1, 1};
    for (unsigned i = 0; i < IR_CONFIRM_CNT; ++i)
        cmd = tick(blocked, 0x18, IR_DETECT_MM, IR_DETECT_MM);
    check(cmd.left == 0 && cmd.right == 0, "dual infrared detection must stop");

    Fsm missingStart;
    enterStart(missingStart);
    for (unsigned i = 0; i < START_FIND_MS / 5 + 2 && !missingStart.finished(); ++i)
        cmd = tick(missingStart, 0);
    check(missingStart.finished() && cmd.left == 0 && cmd.right == 0,
          "missing start stripe must time out with zero output");
}

static void run(const char* name, void (*test)()) {
    const unsigned before = failures;
    test();
    printf("%s: %s\n", before == failures ? "PASS" : "FAIL", name);
}

int main() {
    run("diagonal finishes: 40 angle/speed combinations", diagonalFinish);
    run("diagonal starts: 12 angle/speed combinations", diagonalStart);
    run("broad finish confirmation and one-frame noise", broadFinishAndNoise);
    run("ordinary narrow and wide curves", ordinaryCurves);
    run("expired and interrupted stripe histories", staleHistory);
    run("obstacle and start-timeout stops", stoppingPaths);
    return failures ? 1 : 0;
}
