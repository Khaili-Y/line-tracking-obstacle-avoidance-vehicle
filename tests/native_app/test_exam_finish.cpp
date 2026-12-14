#include <cassert>
#include <cmath>
#include <cstdio>
#include "app/fsm.h"
#include "bsp/motor.h"

constexpr int tick = CTRL_PERIOD_US / 1000;

static LineInfo analyze(uint8_t mask) {
    float samples[GRAY_N]{};
    for (int i = 0; i < GRAY_N; ++i) samples[i] = (mask >> i) & 1;
    return lineAnalyze(samples, GRAY_PITCH_MM, GRAY_REVERSED);
}

struct Car {
    Fsm fsm;
    Motor motor;

    Car(int elapsed, float v = V_BASE_DEFAULT) {
        fsm.reset();
        fsm.tracker().setBaseSpeed(v);
        motor.begin();
        feed(0xff, ARM_WAIT_MS);
        assert(fsm.runMs() == 0);
        feed(0x18, elapsed);
        assert(fsm.state() == Fsm::ST_TRACK && fsm.runMs() == elapsed);
    }

    void feed(uint8_t mask, int ms = tick) {
        const auto line = analyze(mask);
        for (int i = 0; i < ms; i += tick) {
            mock_us += CTRL_PERIOD_US;
            auto cmd = fsm.update(line, IR_NO_TARGET, IR_NO_TARGET, CTRL_PERIOD_US * 1e-6f);
            motor.set(cmd.left, cmd.right, fsm.trackingDrive());
        }
    }

    void checkStop() {
        assert(fsm.state() == Fsm::ST_FINISH && !motor.sentLeft() && !motor.sentRight());
        feed(0x18, 100);
        assert(fsm.state() == Fsm::ST_FINISH && !Serial2.moving);
    }
};

static void fourWide() {
    float pos;
    for (int mask : {0xf0, 0x0f, 0x3e, 0xc3, 0xff})
        assert(!lineTrackingPosition(analyze(mask), 0, GRAY_PITCH_MM, false, pos));
    for (int sign : {-1, 1}) {
        Car car(17000);
        const int wide = sign > 0 ? 0xf0 : 0x0f;
        car.feed(sign > 0 ? 0x20 : 0x04, 200);
        assert(car.fsm.lastTrackPosition() == sign * 15);
        assert(!analyze(wide).narrow && !analyze(wide).all_black);
        for (int i = 0; i < 200; i += tick) {
            car.feed(wide);
            assert(car.fsm.lastTrackPosition() == sign * 20);
            assert(!car.fsm.trackLimited() && car.fsm.state() == Fsm::ST_TRACK);
        }
        assert((sign > 0 ? car.motor.sentRight() : car.motor.sentLeft()) < 0);
        car.feed(sign > 0 ? 0xc0 : 0x03, 50);
        assert(car.fsm.lastTrackPosition() == sign * 30);
        car.feed(wide, 20);
        car.feed(sign > 0 ? 0x30 : 0x0c, 20);
        car.feed(0x18, 100);
        assert(car.fsm.state() == Fsm::ST_TRACK && car.fsm.lastTrackPosition() == 0);
    }
    puts("PASS: both 15 -> 20 mm four-wide turns reverse the inner wheel and return to center");
}

static void recover(Car& car) {
    car.feed(0x20, 100);
    car.feed(0, 550);
    assert(car.fsm.state() == Fsm::ST_LOST);
    car.feed(0x80, 2 * tick);
    assert(car.fsm.state() == Fsm::ST_TRACK && car.fsm.lastTrackPosition() == 35);
}

static void falseFinishes() {
    for (int start : {10500, 17000}) {
        for (int delay : {370, 390}) {
            Car car(start);
            recover(car);
            car.feed(0x18, delay);
            car.feed(0xd8, 20);
            car.feed(0x03, 20);
            assert(car.fsm.state() == Fsm::ST_TRACK);
            if (start < 16000) {
                car.feed(0xff, 30);
                assert(car.fsm.state() == Fsm::ST_TRACK);
            } else {
                car.feed(0xf8);
                car.feed(0xff, 2 * tick);
                assert(car.fsm.state() == Fsm::ST_TRACK);
                car.feed(0x18);
                car.feed(0xfc, 2 * tick);
                car.feed(0x18);
                car.feed(0xfc, 2 * tick);
                assert(car.fsm.state() == Fsm::ST_TRACK);
                car.feed(0xfc);
                car.checkStop();
            }
        }
    }
    Car car(17000);
    recover(car);
    car.feed(0x18, 480);
    car.feed(0xd8, 15);
    car.feed(0x1b, 20);  // no reuse of pre-500 ms hits
    assert(car.fsm.state() == Fsm::ST_TRACK);
    car.feed(0xd8, 20);
    car.checkStop();
    Car expired(17000);
    expired.feed(0xd8, 20);
    expired.feed(0x18, LINE_FOLLOW_FINISH_SWEEP_MS - 20);
    expired.feed(0x1b, 30);
    assert(expired.fsm.state() == Fsm::ST_TRACK);
    Car quick(17000);
    quick.feed(0x1f);
    quick.feed(0x3f, 2 * tick);
    assert(quick.fsm.state() == Fsm::ST_TRACK);
    quick.feed(0x18, LINE_FOLLOW_FINISH_SWEEP_MS);
    quick.feed(0xf8);
    quick.feed(0xff, 2 * tick);
    quick.checkStop();
    puts("PASS: Kashgar split, armed cooldown, independent full stripe and expired sweep");
}

static void rome() {
    int count = 0;
    for (float v : {.34f, .44f, .50f}) {
        const int gate = int(16000 * .34 / v / tick) * tick;
        Car car(gate - 100, v);
        car.feed(0xff, 50);
        assert(car.fsm.state() == Fsm::ST_TRACK);
        car.feed(0x18, 160);
        if (v == .50f) {
            car.feed(0xff, ALLBLACK_HOLD * tick);
            car.checkStop();
            continue;
        }
        // 20 mm transverse stripe, 20 mm approach line. Sweep the sampling phase
        // at both the trial motor model speed and an ideal unloaded upper speed.
        const double model = ESTIMATED_MAX_MMPS * (7.4 / BATTERY_FULL_V) * (v - .18);
        for (double speed : {model, double(ESTIMATED_MAX_MMPS * v)}) {
            const double dy = speed * tick / 1000;
            for (int deg : {0, -20, 20, -30, 30}) {
                const double a = deg * 3.141592653589793 / 180;
                // Either the stripe is skewed on the course or the car itself is yawed.
                for (bool yawed : {false, true}) for (int phase = 0; phase < 20; ++phase) {
                    if (yawed && deg == 0) continue;
                    Car crossing = car;
                    for (double y = -60 + phase * dy / 20; y <= 60; y += dy) {
                        uint8_t mask = 0;
                        for (int i = 0; i < GRAY_N; ++i) {
                            const double x = (i - 3.5) * GRAY_PITCH_MM;
                            const double across = yawed ? x * cos(a) - y * sin(a) : x;
                            const double along = x * sin(a) + y * cos(a);
                            if ((fabs(across) <= 10 && (yawed ? along : y) <= 0) || fabs(along) <= 10)
                                mask |= 1u << i;
                        }
                        crossing.feed(mask);
                        if (crossing.fsm.finished()) {
                            assert(mask);
                            break;
                        }
                    }
                    if (!crossing.fsm.finished())
                        fprintf(stderr, "Miss v=%.2f speed=%.1f angle=%d phase=%d\n", v, speed, deg, phase);
                    crossing.checkStop();
                    ++count;
                }
            }
        }
    }
    printf("PASS: %d Rome finish crossings at v=0.34/0.44 and 0/+/-20/+/-30 deg\n", count);
}

int main() {
    fourWide();
    falseFinishes();
    rome();
}
