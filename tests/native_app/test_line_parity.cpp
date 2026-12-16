// Compile twice and compare every control tick, including the PWM actually sent to the driver.
#include <cassert>
#include <cstdio>
#include "main.cpp"

static void feed(uint8_t mask, int ticks) {
    mock_gray = mask;
    while (ticks--) {
        // Poll between control ticks as on the ESP32. Keep the simulated control clock identical
        // in both builds even though a sonar trigger itself takes 12 us.
        const uint64_t next = mock_us + CTRL_PERIOD_US;
        mock_us = next - 100;
        g_range.poll();
        mock_us = next;
        loop();
        printf("%u %d %d %d %d %u\n", unsigned(g_fsm.state()), g_motor.lastLeft(),
               g_motor.lastRight(), g_motor.sentLeft(), g_motor.sentRight(), g_motor.frames());
    }
}

int main() {
    mock_gpio[PIN_BTN] = HIGH;
    setup();
    feed(0x18, 80);  // allow both sonar channels to complete an empty measurement
    feed(0x0f, 410);
    assert(g_fsm.state() == Fsm::ST_ARM && !Serial2.moving);
#if BOOT_RACE_START
    execCmd("start"); // align the two start conditions before comparing motion
#endif
    feed(0x1f, 405);
    assert(g_fsm.state() == Fsm::ST_START_CLEAR && Serial2.moving);
    feed(0x18, 12);
    feed(0, 1);
    feed(0x18, 30);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    feed(0x10, 15);
    feed(0x30, 10);
    feed(0x1e, 12);
    feed(0x81, 20);
    feed(0xc0, 30);
    feed(0, 60);
    assert(g_fsm.state() == Fsm::ST_LOST);
    feed(0x60, 4);
    feed(0x18, 30);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    execCmd("set v 0.37");
    execCmd("set kp 1.7");
    execCmd("set kd 0.12");
    feed(0x0c, 24);
    feed(0x03, 28);
    feed(0, 310);
    feed(0x18, LINE_FOLLOW_FINISH_ARM_MS / (CTRL_PERIOD_US / 1000) + 30);
    feed(0xff, 12);
    assert(g_fsm.finished() && !Serial2.moving);
}
