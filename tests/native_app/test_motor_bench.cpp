#include <cassert>
#include <cmath>
#include <cstdio>

#include "main.cpp"

static void advance(unsigned ms) {
    for (unsigned elapsed = 0; elapsed < ms; elapsed += CTRL_PERIOD_US / 1000) {
        mock_us += CTRL_PERIOD_US;
        loop();
    }
}

#if DEBUG_CMDS
static void checkFrame(unsigned channel, double expected) {
    double values[4];
    assert(!Serial2.frames.empty());
    assert(std::sscanf(Serial2.frames.back().c_str(),
                       "$Car_Pwm:%lf,%lf,%lf,%lf!",
                       &values[0], &values[1], &values[2], &values[3]) == 4);
    for (unsigned i = 0; i < 4; ++i)
        assert(std::fabs(values[i] - (i == channel ? expected : 0.0)) < 0.000001);
}
#endif

int main() {
    mock_gpio[PIN_BTN] = HIGH;
    mock_gpio[PIN_IR_L] = mock_gpio[PIN_IR_R] = HIGH;
    mock_gray = 0xff;
    setup();
    advance(2100);
    assert(g_paused && !Serial2.moving);
    mock_gray = 0;
    mock_gpio[PIN_BTN] = LOW;
    advance(40);
    mock_gpio[PIN_BTN] = HIGH;
    advance(1000);
    assert(!g_paused && !Serial2.moving);
    advance(1400);
    assert(g_fsm.state() == Fsm::ST_START && g_motor.lastLeft() == 350);
    mock_gray = 0xff;
    advance(30);
    mock_gray = 0x18;
    advance(2000);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    assert(g_motor.lastLeft() == 700 && g_motor.lastRight() == 700);
    mock_gray = GRAY_REVERSED ? 0x08 : 0x10;
    advance(250);
    assert(g_motor.lastLeft() > 700 && g_motor.lastRight() > 0 && g_motor.lastRight() < 700);
    mock_gray = GRAY_REVERSED ? 0x01 : 0x80;
    advance(200);
    assert(g_motor.lastLeft() > 700 && g_motor.lastRight() < 0);
    mock_gray = 0xff;
    advance(40);
    assert(!Serial2.moving && g_fsm.finished());
    advance(2100);
    assert(!Serial2.moving);
    execCmd("stop");
    assert(g_paused && g_gray.calibrated() && !Serial2.moving);
    assert(!g_batt.valid() && g_batt.compScale() == 1.0f);

#if !DEBUG_CMDS
    const char* disabled[] = {"test a 120", "m 120 120", "mp 120 0 0 0"};
    for (const char* command : disabled) {
        execCmd(command);
        advance(100);
        assert(g_paused && !Serial2.moving && g_test_channel >= 4);
    }
    execCmd("save");
    assert(g_gray.loadedFromNvs() && g_paused && !Serial2.moving);
    puts("PASS: DEBUG_CMDS=0 disables bench motion commands and retains save/default mapping");
    return 0;
#else

    const int directions[] = {MOTOR_DIR_A, MOTOR_DIR_B, MOTOR_DIR_C, MOTOR_DIR_D};
    for (unsigned channel = 0; channel < 4; ++channel) {
        char command[24];
        std::snprintf(command, sizeof(command), "test %c 180", 'a' + channel);
        execCmd(command);
        advance(200);
        assert(g_paused && g_test_channel == channel && Serial2.moving);
        checkFrame(channel, 0.180 * directions[channel]);
        // No more host commands: the ESP32 loop must stop the output itself.
        advance(MOTOR_TEST_MS);
        assert(g_paused && g_test_channel >= 4 && !Serial2.moving);
    }
    std::puts("PASS: each wheel test isolates one channel and stops without host input");

    execCmd("test d -120");
    advance(150);
    checkFrame(3, -0.120 * MOTOR_DIR_D);
    execCmd("stop");
    assert(g_paused && g_test_channel >= 4 && !Serial2.moving);
    std::puts("PASS: signed wheel test and immediate serial stop");

    const char* invalid[] = {"test a 1001", "test a -1001", "test a 0",
                             "test e 120", "test a 120 extra", "test a"};
    for (const char* command : invalid) {
        execCmd(command);
        advance(20);
        assert(g_paused && g_test_channel >= 4 && !Serial2.moving);
    }
    std::puts("PASS: invalid or out-of-range wheel commands cannot start a test");

    execCmd("test a 120");
    advance(100);
    assert(Serial2.moving);
    mock_gpio[PIN_BTN] = LOW;
    advance(40);
    assert(g_paused && g_test_channel >= 4 && !Serial2.moving);
    mock_gpio[PIN_BTN] = HIGH;
    advance(40);
    assert(g_paused && !Serial2.moving);
    std::puts("PASS: BOOT stops a wheel test instead of starting the driving state machine");

    execCmd("start");
    assert(!g_paused);
    execCmd("test b 120");
    advance(150);
    assert(g_paused && g_test_channel == 1 && Serial2.moving);
    execCmd("start");
    advance(20);
    assert(!g_paused && g_test_channel >= 4 && !Serial2.moving);
    execCmd("stop");
    std::puts("PASS: driving and wheel-test modes replace each other without residual wheel output");

    // A manual timeout must not hand control back to a previously running FSM.
    const char* manual[] = {"m 120 120", "mp 120 0 0 0"};
    for (const char* command : manual) {
        execCmd("start");
        execCmd(command);
        advance(100);
        assert(g_manual && g_paused && Serial2.moving);
        advance(MANUAL_TIMEOUT_MS + 500);
        assert(!g_manual && g_paused && !Serial2.moving);
    }
    puts("PASS: m/mp timeouts stop and stay paused instead of resuming the FSM");

    execCmd("m 120 120");
    advance(100);
    execCmd("test a 120");
    advance(100);
    assert(!g_manual && g_test_channel == 0);
    execCmd("m 120 120");
    advance(100);
    assert(g_manual && g_test_channel >= 4);
    mock_gpio[PIN_BTN] = LOW;
    advance(40);
    assert(!g_manual && g_paused && !Serial2.moving);
    mock_gpio[PIN_BTN] = HIGH;
    advance(40);
    execCmd("mp 120 0 0 0");
    advance(100);
    execCmd("save");
    assert(!g_manual && g_paused && !Serial2.moving && g_gray.loadedFromNvs());
    puts("PASS: manual/test handover, BOOT and save cancel prior motor modes");

    Motor trimmed;
    trimmed.begin();
    trimmed.setTrim(1.3f, 1.3f);
    for (unsigned i = 0; i < 100; ++i) {
        mock_us += CTRL_PERIOD_US;
        trimmed.set(MOTOR_MAX_PWM, MOTOR_MAX_PWM);
    }
    assert(std::abs(trimmed.lastLeft()) + std::abs(trimmed.lastRight()) <= MOTOR_SUM_MAX);
    trimmed.brake();
    puts("PASS: command sum limit remains effective after trim");

    execCmd("mp 120 0 0 0");
    advance(100);
    mock_watch_sampling = true;
    execCmd("calw");
    mock_watch_sampling = false;
    assert(!g_manual && g_paused && !Serial2.moving && !mock_sampled_while_moving);
    mock_gray = 0;
    execCmd("calb");
    puts("PASS: calibration stops raw manual output before sampling");

    execCmd("test c 120");
    advance(100);
    mock_watch_sampling = true;
    execCmd("calw");
    mock_watch_sampling = false;
    assert(g_paused && g_test_channel >= 4 && !Serial2.moving && !mock_sampled_while_moving);
    std::puts("PASS: manual calibration stops a wheel test before sampling");
    return 0;
#endif
}
