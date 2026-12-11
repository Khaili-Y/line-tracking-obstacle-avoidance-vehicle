#include <cassert>
#include <cmath>
#include <cstdio>
#include "main.cpp"

static void echo(uint8_t pin, uint32_t pulse_us) {
    mock_us += 350;
    mockInputEdge(pin, HIGH);
    mock_us += pulse_us;
    mockInputEdge(pin, LOW);
}

static void checkRanging() {
    RangeSensor range;
    // Verify slot arithmetic survives the ESP32 micros() counter wrapping.
    mock_us = UINT32_MAX - US_SLOT_US / 2;
    range.begin();
    range.poll();
    const uint64_t left_start = mock_us - 12;
    assert(mock_interrupts[PIN_IR_L].handler && !mock_interrupts[PIN_IR_R].handler);
    echo(PIN_IR_R, 500);  // An edge on the other module cannot become a left reading.
    assert(range.readMm(0) == IR_NO_TARGET);
    echo(PIN_IR_L, 1000);
    range.poll();
    assert(std::fabs(range.readMm(0) - 171.3f) < 0.1f);
    mock_us = left_start + US_SLOT_US - 1;
    range.poll();
    assert(!mock_interrupts[PIN_IR_R].handler);
    mock_us++;
    range.poll();
    assert(mock_interrupts[PIN_IR_R].handler && !mock_interrupts[PIN_IR_L].handler);
    echo(PIN_IR_R, 50);  // Reject a short glitch; keep waiting for the real echo.
    range.poll();
    assert(range.readMm(1) == IR_NO_TARGET && mock_interrupts[PIN_IR_R].handler);
    echo(PIN_IR_R, 1500);
    range.poll();
    assert(std::fabs(range.readMm(1) - 256.95f) < 0.1f);

    mock_us = left_start + 2 * US_SLOT_US;
    range.poll();
    assert(mock_interrupts[PIN_IR_L].handler);
    mockInputEdge(PIN_IR_L, HIGH);  // A rising edge without a fall is a timeout.
    mock_us += US_ECHO_TIMEOUT_US;
    range.poll();
    assert(range.readMm(0) == IR_NO_TARGET && !mock_interrupts[PIN_IR_L].handler);
    mockInputEdge(PIN_IR_L, LOW);
    mock_us += US_STALE_US;
    assert(range.readMm(1) == IR_NO_TARGET);
    puts("PASS: staggered sonar, channel isolation, pulse conversion, timeout, staleness and clock wrap");
}

static LineInfo maskLine(uint8_t mask) {
    float values[GRAY_N];
    for (uint8_t i = 0; i < GRAY_N; ++i) values[i] = (mask >> i) & 1;
    return lineAnalyze(values, GRAY_PITCH_MM, false);
}

static void enterTrack(Fsm& fsm) {
    const LineInfo stripe = maskLine(0xff), narrow = maskLine(0x18);
    fsm.reset();
    for (int i = 0; i < 500; ++i) {
        const Fsm::Cmd cmd = fsm.update(stripe, 180, IR_NO_TARGET, 0.005f);
        assert(fsm.state() == Fsm::ST_ARM && cmd.left == 0 && cmd.right == 0);
    }
    for (int i = 0; i < 410 && fsm.state() == Fsm::ST_ARM; ++i)
        fsm.update(stripe, IR_NO_TARGET, IR_NO_TARGET, 0.005f);
    assert(fsm.state() == Fsm::ST_START_CLEAR);
    for (int i = 0; i < 40 && fsm.state() == Fsm::ST_START_CLEAR; ++i)
        fsm.update(narrow, IR_NO_TARGET, IR_NO_TARGET, 0.005f);
    assert(fsm.state() == Fsm::ST_TRACK);
}

static void checkAvoidance() {
    const LineInfo narrow = maskLine(0x18);
    for (bool on_left : {false, true}) {
        Fsm fsm;
        enterTrack(fsm);
        const Fsm::Cmd blocked = fsm.update(narrow, 160, 190, 0.005f);
        assert(fsm.state() == Fsm::ST_TRACK && blocked.left == 0 && blocked.right == 0);
        fsm.update(narrow, on_left ? 180 : IR_NO_TARGET,
                   on_left ? IR_NO_TARGET : 180, 0.005f);
        assert(fsm.state() == Fsm::ST_AVOID);
        const Fsm::Cmd turn = fsm.update(narrow, IR_NO_TARGET, IR_NO_TARGET, 0.005f);
        assert(on_left ? turn.left > turn.right : turn.right > turn.left);
    }
    puts("PASS: sonar blocks launch with an obstacle, stops on ambiguous echoes and steers away on both sides");
}

int main() {
    checkRanging();
    checkAvoidance();
    mock_gpio[PIN_BTN] = HIGH;
    setup();
    assert(g_paused && !Serial2.moving);
    execCmd("set v 1");
    assert(g_v == US_CRUISE_MAX);
    execCmd("start");
    assert(!g_paused && g_fsm.state() == Fsm::ST_ARM);
    execCmd("stop");
    assert(g_paused && !Serial2.moving);
    puts("PASS: ultrasonic build boots paused and caps cruise speed");
}
