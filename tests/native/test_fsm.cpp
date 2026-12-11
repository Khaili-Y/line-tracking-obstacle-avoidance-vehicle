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
    const float speeds[] = {100, 200, 300, 400, 800, 1000, 1200};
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

static void raceStartAndLineRecovery() {
    const bool directions[] = {false, true};
    for (bool right : directions) {
        const uint8_t edge = right ? 0xc0 : 0x03;
        check(analyze(edge).narrow, "a connected edge pattern is a narrow track");
        const float pos = analyze(edge).pos_mm;
        check(pos == (right ? 30.0f : -30.0f), "edge positions match physical channel order");
        check(!analyze(0x81).narrow && !analyze(0xff).narrow && !analyze(0).narrow,
              "split, broad and white inputs are not narrow tracks");

        Fsm fsm;
        enterStart(fsm);
        for (unsigned i = 0; i < ALLBLACK_HOLD; ++i) tick(fsm, 0xff);
        const auto exit = tick(fsm, edge);
        const int exit_outside = right ? exit.left : exit.right;
        const int exit_inside = right ? exit.right : exit.left;
        check(fsm.state() == Fsm::ST_START_CLEAR &&
                  exit_outside == SHARP_OUTSIDE_FLOOR && exit_inside == -SHARP_REVERSE_FLOOR,
              "the low-speed edge turn must drive the outside forward and reverse the inside");
        const auto gap_after_start = tick(fsm, 0);
        const int gap_outside = right ? gap_after_start.left : gap_after_start.right;
        const int gap_inside = right ? gap_after_start.right : gap_after_start.left;
        check(gap_outside > 0 && gap_inside < 0,
              "a brief gap just after the start must keep the sharp turn");

        enterTrack(fsm);
        tick(fsm, edge);
        for (unsigned i = 0; i < 20; ++i) {
            const auto recover = tick(fsm, 0);
            const int outside = right ? recover.left : recover.right;
            const int inside = right ? recover.right : recover.left;
            check(outside > 0 && inside < 0 && outside >= SHARP_OUTSIDE_FLOOR,
                  "brief white gap must preserve the sharp turn direction");
        }
        const auto back_on_line = tick(fsm, edge);
        const int back_outside = right ? back_on_line.left : back_on_line.right;
        const int back_inside = right ? back_on_line.right : back_on_line.left;
        check(fsm.state() == Fsm::ST_TRACK && back_outside > 0 && back_inside < 0,
              "reacquiring the edge must resume turning in the same direction");
    }
}

static void raceFirstCurveBeforeAcceleration() {
    Fsm fsm;
    enterTrack(fsm);
    for (unsigned i = 0; i < 25; ++i) {
        const auto cmd = tick(fsm, 0x18);
        check(cmd.left == 350 && cmd.right == 350,
              "clearing the start stripe must not immediately release cruise speed");
    }
    for (unsigned i = 0; i < 60; ++i) {
        const auto cmd = tick(fsm, 0x10);
        check(cmd.left <= 385 && cmd.left + cmd.right < 700 && cmd.left > cmd.right && cmd.right > 0,
              "the first right bend must retain launch pace and forward differential");
    }
    for (unsigned i = 0; i < 25; ++i) {
        const auto cmd = tick(fsm, 0x18);
        check(cmd.left == 350 && cmd.right == 350,
              "a curve must reset straight confirmation before acceleration");
    }
    Fsm::Cmd cmd = {0, 0};
    for (unsigned i = 0; i < 65; ++i) cmd = tick(fsm, 0x18);
    check(cmd.left == 700 && cmd.right == 700,
          "a sustained centered line must release cruise speed");
}

static void raceCornering() {
    Fsm fsm;
    enterTrack(fsm);
    for (unsigned i = 0; i < 90; ++i) tick(fsm, 0x18);
    const auto straight = tick(fsm, 0x18);
    check(straight.left == 700 && straight.right == 700, "race straight targets 70% PWM");
    for (unsigned i = 0; i < 40; ++i) tick(fsm, 0x10);
    const auto gentle = tick(fsm, 0x10);
    tick(fsm, 0x80);
    const auto sharp = tick(fsm, 0x80);
    tick(fsm, 0x01);
    const auto mirror = tick(fsm, 0x01);
    check(gentle.left >= straight.left && gentle.left > gentle.right && gentle.right > 0,
          "gentle right turn keeps inside turning slowly forward");
    check(sharp.left > gentle.left && sharp.right < 0,
          "tight turn boosts the outside forward and reverses the inside");
    check(sharp.left - sharp.right > gentle.left - gentle.right, "tight turn increases differential");
    check(sharp.left == mirror.right && sharp.right == mirror.left, "race turns must mirror");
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

static void enterAvoidanceRecovery(Fsm& fsm, bool obstacle_on_right) {
    enterTrack(fsm);
    for (unsigned i = 0; i < IR_CONFIRM_CNT; ++i)
        tick(fsm, 0x18, obstacle_on_right ? IR_NO_TARGET : IR_DETECT_MM,
             obstacle_on_right ? IR_DETECT_MM : IR_NO_TARGET);
    check(fsm.state() == Fsm::ST_AVOID, "one-sided obstacle must enter AVOID");

    const unsigned ticks = AVOID_BLIND_MS * 1000 / CTRL_PERIOD_US + 4;
    for (unsigned i = 0; i < ticks; ++i) tick(fsm, 0);
    check(fsm.avoider().phase() == Avoider::PH_RECOVER, "car must enter recovery after passing the obstacle");
}

static void avoiderConfirmsMainLine() {
    constexpr unsigned confirmation_frames = 12;
    Fsm fsm;
    enterAvoidanceRecovery(fsm, true);

    const uint8_t rejected_masks[] = {0x08, 0x7e, 0x14, 0x06};
    for (uint8_t mask : rejected_masks) {
        Fsm::Cmd cmd = {0, 0};
        for (unsigned i = 0; i < confirmation_frames; ++i) cmd = tick(fsm, mask);
        check(fsm.state() == Fsm::ST_AVOID && cmd.left > cmd.right,
              "isolated, broad, split or wrong-side black marks must not steer recovery");
    }

    for (unsigned i = 1; i < confirmation_frames; ++i) tick(fsm, 0x18);
    check(fsm.state() == Fsm::ST_AVOID, "a short run of narrow black samples must not end avoidance");
    tick(fsm, 0);

    for (unsigned i = 1; i < confirmation_frames; ++i) tick(fsm, 0xc0);
    tick(fsm, 0x18);
    check(fsm.state() == Fsm::ST_AVOID, "a sudden line position jump must restart confirmation");
    for (unsigned i = 1; i < confirmation_frames; ++i) tick(fsm, 0x18);
    check(fsm.state() == Fsm::ST_AVOID, "the counter must restart after rejecting a position jump");
    tick(fsm, 0x18);
    check(fsm.state() == Fsm::ST_TRACK, "a confirmed centered line must restore TRACK");
}

static void avoiderCentersOnConfirmedLine() {
    Fsm fsm;
    enterAvoidanceRecovery(fsm, false);

    const Fsm::Cmd search = tick(fsm, 0x60);
    check(fsm.state() == Fsm::ST_AVOID && search.right > search.left,
          "the expected search direction must mirror with obstacle side");
    for (unsigned i = 0; i < 40; ++i) tick(fsm, 0x03);
    check(fsm.state() == Fsm::ST_AVOID, "detecting the main line at the edge is not yet centered recovery");
    tick(fsm, 0x06);
    tick(fsm, 0x0c);
    tick(fsm, 0x18);
    for (unsigned i = 0; i < 40 && fsm.state() == Fsm::ST_AVOID; ++i) tick(fsm, 0x18);
    check(fsm.state() == Fsm::ST_TRACK, "a stable line moving from the left edge to center must restore TRACK");
}

static void avoidanceStopInterruptsConfirmation() {
    Fsm fsm;
    enterAvoidanceRecovery(fsm, true);

    for (unsigned i = IR_CONFIRM_CNT; i < AVOID_RECOVER_CONFIRM_FRAMES; ++i)
        tick(fsm, 0x18);
    Fsm::Cmd cmd = {0, 0};
    for (unsigned i = 0; i < IR_CONFIRM_CNT; ++i)
        cmd = tick(fsm, 0x18, IR_DETECT_MM, IR_DETECT_MM);
    check(fsm.state() == Fsm::ST_AVOID && cmd.left == 0 && cmd.right == 0,
          "dual infrared detection must stop during recovery");

    for (unsigned i = 1; i < AVOID_RECOVER_CONFIRM_FRAMES; ++i) tick(fsm, 0x18);
    check(fsm.state() == Fsm::ST_AVOID, "frames from before a protective stop must not count after it");
    tick(fsm, 0x18);
    check(fsm.state() == Fsm::ST_TRACK, "recovery must resume after a fresh confirmation");
}

static void run(const char* name, void (*test)()) {
    const unsigned before = failures;
    test();
    printf("%s: %s\n", before == failures ? "PASS" : "FAIL", name);
}

int main() {
    run("diagonal finishes: 70 angle/speed combinations", diagonalFinish);
    run("diagonal starts: 12 angle/speed combinations", diagonalStart);
    run("broad finish confirmation and one-frame noise", broadFinishAndNoise);
    run("early race turn and directional line recovery", raceStartAndLineRecovery);
    run("race first curve before acceleration", raceFirstCurveBeforeAcceleration);
    run("race straight and graded turns", raceCornering);
    run("ordinary narrow and wide curves", ordinaryCurves);
    run("expired and interrupted stripe histories", staleHistory);
    run("obstacle and start-timeout stops", stoppingPaths);
    run("avoidance rejects black marks and confirms consecutive main-line frames", avoiderConfirmsMainLine);
    run("avoidance continues until the confirmed line is centered", avoiderCentersOnConfirmedLine);
    run("a protective stop interrupts line confirmation during avoidance", avoidanceStopInterruptsConfirmation);
    return failures ? 1 : 0;
}
