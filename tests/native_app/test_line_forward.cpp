#include <cassert>
#include <cstdio>
#include "main.cpp"

// Exercise the complete gray input -> state machine -> motor UART path.
static void feed(uint8_t mask, int ms) {
    mock_gray = mask;
    for (int t = 0; t < ms; t += 5) {
        // Poll between control ticks, as in test_line_parity. A 12 us sonar
        // pulse at the tick itself would make the 60 ms boundary test 60.012 ms.
        const auto next = g_last_us + CTRL_PERIOD_US;
        mock_us = next - 100;
        g_range.poll();
        mock_us = next;
        loop();
    }
}

static void launch() {
    execCmd("start");
    feed(0x1f, 2020);
    feed(0x18, 500);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    assert(g_motor.sentLeft() == 340 && g_motor.sentRight() == 340);
}

static bool searchWhileMoving(int sign) {
    launch();
    feed(sign > 0 ? 0x60 : 0x06, 120);  // 20 mm, ordinary loss
    feed(0, 60);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    int last = 0, changes = 0;
    bool moving = true, forward = true, followsEdge = false;
    int fastest = 0;
    for (int ms = 0; ms < 30000; ms += 5) {
        feed(0, 5);
        const int l = g_motor.sentLeft(), r = g_motor.sentRight();
        moving &= g_fsm.state() == Fsm::ST_LOST && l + r > 0;
        if (ms >= 60) {
            forward &= l >= 0 && r >= 0 && l + r >= 340;
            if (l > fastest) fastest = l;
            if (r > fastest) fastest = r;
        }
        const int side = (l > r + 50) - (r > l + 50);
        if (ms == 120) followsEdge = side == sign;
        if (side && last && side != last) ++changes;
        if (side) last = side;
    }
    std::printf("edge=%d moving=%d forward=%d follows_edge=%d direction_changes=%d\n",
                sign, moving, forward, followsEdge, changes);
    std::printf("peak PWM during settled search=%d\n", fastest);
    if (!moving || !forward || !followsEdge || changes < 10 || fastest > 290) return false;
    feed(0x81, 30); // split marks and a single flash must not release search
    feed(0x18, 5);
    assert(g_fsm.state() == Fsm::ST_LOST);
    feed(0, 15);
    feed(0x18, 10);
    assert(g_fsm.state() == Fsm::ST_TRACK && Serial2.moving);
    feed(0x18, 800);
    assert(g_motor.sentLeft() == 340 && g_motor.sentRight() == 340);
    feed(0xff, 50);
    assert(g_fsm.state() == Fsm::ST_FINISH && !Serial2.moving);
    return true;
}

// Reproduce a line running off the outside of the array at a right-angle bend.
// Both a prompt exit and an entirely missing exit must be handled.
static void corner(int sign, bool exitVisible) {
    launch();
    feed(sign > 0 ? 0x60 : 0x06, 50);
    feed(sign > 0 ? 0xc0 : 0x03, 65);
    if (exitVisible) feed(sign > 0 ? 0x80 : 0x01, 60);
    feed(0, 60);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    for (int ms = 0; ms < (exitVisible ? 280 : 6000); ms += 5) {
        feed(0, 5);
        const int l = g_motor.sentLeft(), r = g_motor.sentRight();
        assert(g_fsm.state() == Fsm::ST_LOST && l + r > 0);
        if (ms < 640) assert(sign * (l - r) > 700);
        if (ms >= 720) assert(l >= 0 && r >= 0 && l <= 340 && r <= 340);
        if (ms == 850) assert(sign * (l - r) > 50);
        if (ms == 1400) assert(sign * (l - r) < -50);
    }
    feed(0x18, 5);
    assert(g_fsm.state() == Fsm::ST_LOST);
    feed(0x18, 5);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    feed(0x18, 200);
    assert(g_motor.sentLeft() == 340 && g_motor.sentRight() == 340);
}

static void catchOuterEdge(int sign) {
    launch();
    const uint8_t edge = sign > 0 ? 0x80 : 0x01;
    feed(sign > 0 ? 0x30 : 0x0c, 40);
    feed(sign > 0 ? 0x60 : 0x06, 50);
    feed(edge, 100);
    const auto diff = [sign]() { return sign * (g_motor.sentLeft() - g_motor.sentRight()); };
    feed(0, 830);
    assert(g_fsm.state() == Fsm::ST_LOST && diff() >= 950);
    feed(0, 490);  // about 1260 ms in LOST before the fleeting outer edge
    assert(diff() > 0);
    feed(0, 420);
    assert(diff() < 0);   // even if already sweeping the other way
    feed(edge, 5);
    assert(g_fsm.state() == Fsm::ST_LOST);
    feed(edge, 5);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    feed(edge, 25);
    assert(diff() >= 500);
    feed(edge, 40);
    assert(diff() >= 950);
    feed(0x18, 250);
    assert(g_motor.sentLeft() == 340 && g_motor.sentRight() == 340);
}

static bool steering(int sign) {
    launch();
    const auto diff = [sign]() { return sign * (g_motor.sentLeft() - g_motor.sentRight()); };
    feed(sign > 0 ? 0x10 : 0x08, 120);
    const int near = diff();
    feed(sign > 0 ? 0x30 : 0x0c, 100);
    const int bend = diff();
    assert(g_motor.sentLeft() + g_motor.sentRight() <= 300);
    feed(sign > 0 ? 0x20 : 0x04, 40);
    const int entry = diff();
    feed(sign > 0 ? 0x60 : 0x06, 70);
    const int tight = diff();
    std::printf("turn=%d 5mm=%d 10mm=%d 15mm=%d 20mm=%d\n", sign, near, bend, entry, tight);
    feed(0x18, 200);
    assert(g_motor.sentLeft() == 340 && g_motor.sentRight() == 340);
    return near > 0 && near <= 55 && bend >= 155 && entry >= 330 && tight >= 700;
}

static void manualStops() {
    for (bool button : {false, true}) {
        launch();
        feed(0, 1000);
        assert(g_fsm.state() == Fsm::ST_LOST && Serial2.moving);
        if (button) {
            mock_gpio[PIN_BTN] = LOW;
            feed(0, 45);
            mock_gpio[PIN_BTN] = HIGH;
        } else {
            execCmd("stop");
        }
        assert(g_paused && !Serial2.moving);
        feed(0xff, 2300);
        assert(g_paused && !Serial2.moving);
    }
}

// An S turn can carry the line across the center just as the sensors go white.
static bool crossing(int from) {
    launch();
    feed(from > 0 ? 0x30 : 0x0c, 160);
    feed(from > 0 ? 0x10 : 0x08, 30);
    feed(0x18, 25);
    feed(0, 180);
    assert(g_fsm.state() == Fsm::ST_LOST);
    const int diff = g_motor.sentLeft() - g_motor.sentRight();
    std::printf("crossing from=%d search differential=%d\n", from, diff);
    return from * diff < 0;
}

int main() {
    mock_gpio[PIN_BTN] = HIGH;
    setup();
    feed(0, 2500);
    assert(g_fsm.state() == Fsm::ST_ARM && !Serial2.moving);
#if BOOT_RACE_START
    execCmd("start");
#endif
    feed(0x1f, 2020);
    feed(0, 4100);
#if BOOT_RACE_START
    assert(g_fsm.state() == Fsm::ST_LOST && Serial2.moving);
    feed(0x18, 200);
    assert(g_fsm.state() == Fsm::ST_TRACK && Serial2.moving);
#else
    assert(g_fsm.state() == Fsm::ST_START_TIMEOUT && !Serial2.moving);
#endif
    bool ok = true;
    for (int sign : {-1, 1}) {
        catchOuterEdge(sign);
        corner(sign, true);
        corner(sign, false);
        ok &= searchWhileMoving(sign);
        ok &= steering(sign);
        ok &= crossing(sign);
    }
    manualStops();
    if (!ok) return 1;
    std::puts("PASS: stronger turns, continuous forward sweeps, reacquisition and stop controls");
}
