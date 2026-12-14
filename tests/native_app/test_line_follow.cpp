#include <cassert>
#include <cstdio>
#include <cstdlib>

#include "main.cpp"

static void advance(unsigned ms) {
    for (unsigned elapsed = 0; elapsed < ms; elapsed += CTRL_PERIOD_US / 1000) {
        mock_us += CTRL_PERIOD_US;
        loop();
    }
}

static void pressBoot() {
    mock_gpio[PIN_BTN] = LOW;
    advance(40);
    mock_gpio[PIN_BTN] = HIGH;
    advance(40);
}

static Tracker makeTracker(float speed = V_BASE_DEFAULT) {
    Tracker tracker;
    tracker.setGains(KP_DEFAULT, KD_DEFAULT);
    tracker.setBaseSpeed(speed);
    return tracker;
}

static Tracker::Cmd stableTurn(float pos, float speed = V_BASE_DEFAULT, float scale = 1.0f) {
    Tracker tracker = makeTracker(speed);
    Tracker::Cmd output{};
    for (int i = 0; i < 16; ++i) output = tracker.step(pos, 0.0f, scale, 0.005f, true);
    return output;
}

static LineInfo analyzeMask(uint8_t mask, bool reversed = GRAY_REVERSED) {
    float samples[GRAY_N]{};
    for (uint8_t i = 0; i < GRAY_N; ++i) samples[i] = (mask >> i) & 1U;
    return lineAnalyze(samples, GRAY_PITCH_MM, reversed);
}

static void testEdgePairRejectsOppositeSingleton() {
    const auto right = analyzeMask(0xc8, false);  // r3, r6, r7
    const auto left = analyzeMask(0x13, false);   // r0, r1, r4
    assert(right.pos_mm == 30.0f && left.pos_mm == -30.0f
           && "the outer pair must set the line position despite one opposite hit");
    assert(analyzeMask(0xc8, true).pos_mm == -30.0f);
    assert(right.active == 3 && right.black_mask == 0xc8 && !right.narrow && !right.lost);
    assert(left.active == 3 && left.black_mask == 0x13 && !left.narrow && !left.lost);
    assert(analyzeMask(0x88, false).pos_mm == 15.0f && "two separated singletons have no preferred side");
    assert(analyzeMask(0xc3, false).pos_mm == 0.0f && "two edge pairs have no preferred side");
    const auto stripe = analyzeMask(0xff);
    assert(stripe.all_black && stripe.active == GRAY_N && stripe.black_mask == 0xff);
}

static void testSharpTurnDifferential() {
    const int cruise = stableTurn(0.0f).left;
    const auto near_center = stableTurn(5.0f);
    assert(near_center.left > near_center.right && near_center.left - near_center.right <= 0.15f * cruise
           && "one center-probe step must produce a small correction");

    const auto entry_right = stableTurn(15.0f);
    const auto entry_left = stableTurn(-15.0f);
    assert(entry_right.left >= 360 && entry_right.left <= 375 && entry_right.right > 0
           && "the inner wheel must still drive forward at 15 mm");
    assert(entry_right.left == entry_left.right && entry_right.right == entry_left.left);

    const auto sharp_right = stableTurn(35.0f);
    const auto sharp_left = stableTurn(-35.0f);
    assert(sharp_right.left == 420 && sharp_right.right == -340 &&
           sharp_right.left + sharp_right.right == 80
           && "sustained edge error must keep the outside wheel capped and the mean positive");
    assert(sharp_right.left == sharp_left.right && sharp_right.right == sharp_left.left);
}

static void assertBothOutsideWheelsDrive(bool turn_right) {
    double a, b, c, d;
    assert(!Serial2.frames.empty());
    assert(std::sscanf(Serial2.frames.back().c_str(), "$Car_Pwm:%lf,%lf,%lf,%lf!", &a, &b, &c, &d) == 4);
    const double left = a * MOTOR_DIR_A;
    const double right = b * MOTOR_DIR_B;
    assert(left == c * MOTOR_DIR_C && right == d * MOTOR_DIR_D
           && "normal driving must command both wheels on each side");
    assert((turn_right ? left : right) >= V_BASE_DEFAULT
           && "both outside wheels must receive forward drive in a turn");
}

static void testTurnTransition() {
    const auto start = stableTurn(15.0f);
    const auto coast = stableTurn(18.0f);
    const auto reverse = stableTurn(20.0f);
    const auto tight = stableTurn(35.0f);
    assert(start.right > 0 && coast.right == 0 && reverse.right < 0 && tight.right < reverse.right);

    constexpr float higher_test_speed = 0.70f;
    auto previous = stableTurn(0.0f, higher_test_speed);
    for (int tenth_mm = 1; tenth_mm <= 350; ++tenth_mm) {
        const float pos = tenth_mm * 0.1f;
        const auto right = stableTurn(pos, higher_test_speed);
        const auto left = stableTurn(-pos, higher_test_speed);
        assert(left.left == right.right && left.right == right.left);
        assert(right.left >= right.right && right.right <= previous.right);
        assert(previous.right - right.right <= 35 && "inner PWM must ramp through a narrow coast window");
        previous = right;
    }

    // Adjacent digital probe patterns can move the centroid between 15 and 20 mm.
    auto right = makeTracker();
    auto left = makeTracker();
    for (int i = 0; i < 20; ++i) {
        const float pos = i % 2 == 0 ? 15.0f : 20.0f;
        const auto right_cmd = right.step(pos, 0.0f, 1.0f, 0.005f, true);
        const auto left_cmd = left.step(-pos, 0.0f, 1.0f, 0.005f, true);
        assert(right_cmd.left == left_cmd.right && right_cmd.right == left_cmd.left);
        assert(right_cmd.right >= 0 && "adjacent probe changes must not repeatedly kick into reverse");
    }

    const auto low = stableTurn(35.0f, 0.12f, 0.5f);
    assert(low.left > 60 && low.right < 0 && low.left + low.right >= 30);
    const auto zero = stableTurn(35.0f, 0.12f, 0.0f);
    assert(zero.left == 0 && zero.right == 0);

    for (int millimeters = 0; millimeters <= 35; ++millimeters) {
        const auto fast = stableTurn(static_cast<float>(millimeters), 1.0f);
        assert(fast.left <= MOTOR_MAX_PWM && fast.left + std::abs(fast.right) <= MOTOR_SUM_MAX);
    }
}

static void testTransientSteer() {
    constexpr float dt = CTRL_PERIOD_US / 1e6f;
    auto steady = makeTracker();
    Tracker::Cmd settled{};
    for (int i = 0; i < 20; ++i) settled = steady.step(5.0f, 0.0f, 1.0f, dt, true);
    const int settled_difference = settled.left - settled.right;
    assert(settled_difference > 0);

    auto alternating = makeTracker();
    for (int i = 0; i < 20; ++i) {
        const float pos = i % 2 == 0 ? 10.0f : -10.0f;
        const auto cmd = alternating.step(pos, 0.0f, 1.0f, dt, true);
        assert(cmd.left >= 0 && cmd.right >= 0
               && "alternating center offsets must not trigger an inside reversal");
    }

    steady.reset();
    const auto first = steady.step(5.0f, 0.0f, 1.0f, dt, true);
    assert(first.left - first.right < settled_difference && "reset must clear the bend confirmation");

    auto crossover = makeTracker();
    crossover.setGains(KP_DEFAULT, 0.0f);  // Isolate the transient steering gate from the derivative.
    Tracker::Cmd before{};
    for (int i = 0; i < 20; ++i) before = crossover.step(10.0f, 0.0f, 1.0f, dt, true);
    const auto after = crossover.step(-10.0f, 0.0f, 1.0f, dt, true);
    assert(after.right > after.left && after.right - after.left < before.left - before.right
           && "a one-step 10 mm crossover must be softened");
    const auto sharp = crossover.step(15.0f, 0.0f, 1.0f, dt, true);
    const auto settled15 = stableTurn(15.0f);
    assert(sharp.left == settled15.left && sharp.right == settled15.right);
}

static void testStraightAndReturn() {
    constexpr float dt = CTRL_PERIOD_US * 1e-6f;
    for (float sign : {-1.0f, 1.0f}) {
        auto tracker = makeTracker();
        for (int frame = 0; frame < 20; ++frame) tracker.step(sign * 35, 0, 1, dt, true);
        const auto returning = tracker.step(sign * 20, 0, 1, dt, true);
        assert(returning.left >= 0 && returning.right >= 0
               && "a returning raw 20 mm line must release reverse even with a lagging position filter");
        Tracker::Cmd held{};
        for (int i = 0; i < 80; ++i) held = tracker.step(sign * 20, 0, 1, dt, true);
        assert((sign > 0 ? held.right : held.left) == -306 && "a sustained bend must recover full torque");
        for (int i = 0; i < 80; ++i) tracker.step(sign * 25, 0, 1, dt, true);
        const auto jitter = tracker.step(sign * 20, 0, 1, dt, true);
        assert((sign > 0 ? jitter.right : jitter.left) < 0 && "one outer probe step must not cancel reverse");
        for (float mm : {15.f, 10.f, 0.f, -15.f, 15.f, -10.f, 5.f, 15.f}) {
            const auto cmd = tracker.step(sign * mm, 0, 1, dt, true);
            assert(cmd.left > 0 && cmd.right > 0 && "no zero or reverse target through 15 mm");
        }
        for (int i = 0; i < 60; ++i) tracker.step(sign * 15, 0, 1, dt, true);
        const auto brake_yaw = tracker.step(sign * 10, 0, 1, dt, true);
        const float counter = sign * (brake_yaw.right - brake_yaw.left);
        assert(brake_yaw.left > 0 && brake_yaw.right > 0 && counter > 0 && counter < 220);
        for (int i = 0; i < 60; ++i) held = tracker.step(sign * 10, 0, 1, dt, true);
        assert((held.left - held.right) * sign > 0 && "same-side return damping must release");
    }
    Motor motor;
    motor.begin();
    for (int mm : {10, 15, 18, 20, 25, 30, 35}) {
        const auto cmd = stableTurn(mm);
        for (int i = 0; i < 100; ++i) {
            mock_us += CTRL_PERIOD_US;
            motor.set(cmd.left, cmd.right, true);
        }
        const int outer = motor.lastLeft(), inner = motor.lastRight();
        if (mm == 10) assert(outer == 353 && inner == 233);
        if (mm == 15) assert(outer == 372 && inner == 71 && inner == cmd.right);
        if (mm == 18) assert(inner == 0);
        if (mm == 20) assert(outer == 393 && inner == -306);
        if (mm == 25) assert(outer == 406 && inner == -325);
        if (mm >= 30) assert(outer == 420 && inner == -340);
    }
}

static void testDerivativeDampsReturnAndMotorMapsDeadzone() {
    constexpr float dt = CTRL_PERIOD_US / 1e6f;
    auto damped = makeTracker();
    auto proportional = makeTracker();
    proportional.setGains(KP_DEFAULT, 0.0f);
    for (int i = 0; i < 20; ++i) {
        damped.step(20.0f, 0.0f, 1.0f, dt, true);
        proportional.step(20.0f, 0.0f, 1.0f, dt, true);
    }
    const auto pd = damped.step(15.0f, 0.0f, 1.0f, dt, true);
    const auto p = proportional.step(15.0f, 0.0f, 1.0f, dt, true);
    assert(pd.left > 0 && pd.right > 0 && std::abs(pd.left - pd.right) < p.left - p.right
           && "the derivative must reduce steering effort as the error falls");

    for (int i = 0; i < 20; ++i) {
        damped.step(35.0f, 0.0f, 1.0f, dt, true);
        proportional.step(35.0f, 0.0f, 1.0f, dt, true);
    }
    Tracker::Cmd pd_edge{}, p_edge{};
    for (int i = 0; i < 4; ++i) {
        pd_edge = damped.step(29.0f, 0.0f, 1.0f, dt, true);
        p_edge = proportional.step(29.0f, 0.0f, 1.0f, dt, true);
    }
    assert(pd_edge.left - pd_edge.right < p_edge.left - p_edge.right
           && "damping must still reduce a tight turn as the line returns");

    Motor motor;
    motor.begin();
    for (int i = 0; i < 100; ++i) motor.set(20, -20, true);
    assert(motor.lastLeft() >= LINE_FOLLOW_MOTOR_START_PWM && motor.lastRight() == -motor.lastLeft());
    motor.set(0, 0, true);
    assert(motor.lastLeft() == 0 && motor.lastRight() == 0);
    for (int i = 0; i < 100; ++i) motor.set(20, -20);
    assert(motor.lastLeft() == 20 && motor.lastRight() == -20);

    const auto sharp = stableTurn(35.0f);
    for (int i = 0; i < 100; ++i) motor.set(sharp.left, sharp.right, true);
    assert(motor.lastLeft() == 420 && motor.lastRight() == -340 &&
           motor.lastLeft() - motor.lastRight() == 760
           && "the mapped sharp turn must retain a modest positive mean PWM");
    for (int mm = 20; mm <= 35; ++mm) {
        const auto cmd = stableTurn(mm);
        for (int i = 0; i < 100; ++i) motor.set(cmd.left, cmd.right, true);
        const int sum = motor.lastLeft() + motor.lastRight();
        assert(sum >= 60 && sum <= 90 && "large errors should retain 30 to 45 per mille mean");
    }
}

static void testTrackingSlewAndUartReversal() {
    Motor motor;
    motor.begin();
    const auto tick = [&motor](int16_t left, int16_t right) {
        mock_us += CTRL_PERIOD_US;
        motor.set(left, right, true);
    };
    tick(340, 340);
    assert(motor.lastRight() >= LINE_FOLLOW_MOTOR_START_PWM);
    for (int i = 0; i < 60; ++i) tick(340, 340);
    assert(motor.lastLeft() == 340 && motor.lastRight() == 340);

    Serial2.frames.clear();
    tick(470, -200);
    assert(motor.lastLeft() == 340 + LINE_FOLLOW_TURN_SLEW);
    for (int i = 1; i < 26; ++i) tick(470, -200);
    assert(motor.lastLeft() == 470 && motor.lastRight() <= -260);
    bool transmitted_zero = false;
    bool transmitted_reverse = false;
    for (const auto& frame : Serial2.frames) {
        double a, b, c, d;
        assert(std::sscanf(frame.c_str(), "$Car_Pwm:%lf,%lf,%lf,%lf!", &a, &b, &c, &d) == 4);
        const double right = b * MOTOR_DIR_B;
        if (right == 0.0) transmitted_zero = true;
        if (right < 0.0) {
            assert(transmitted_zero && right <= -LINE_FOLLOW_MOTOR_START_PWM / 1000.0);
            transmitted_reverse = true;
        }
    }
    assert(transmitted_reverse);
    motor.brake();
}

static void testReturnFrames() {
    constexpr float dt = CTRL_PERIOD_US * 1e-6f;
    for (int sign : {-1, 1}) {
        for (int phase : {0, 1}) {
            Motor motor;
            motor.begin();
            auto tracker = makeTracker();
            const auto tick = [&](int mm) {
                mock_us += CTRL_PERIOD_US;
                const auto cmd = tracker.step(sign * mm, 0, 1, dt, true);
                Serial2.frames.clear();
                motor.set(cmd.left, cmd.right, true);
            };
            for (int i = 0; i < 100 + phase; ++i) tick(15);
            int settled_ms = -1;
            for (int i = 0; i < 40; ++i) {
                tick(0);
                if (Serial2.frames.empty()) continue;
                double a, b, c, d;
                assert(std::sscanf(Serial2.frames.back().c_str(), "$Car_Pwm:%lf,%lf,%lf,%lf!", &a, &b, &c, &d) == 4);
                if (a * MOTOR_DIR_A != 0.340 || b * MOTOR_DIR_B != 0.340 ||
                    c * MOTOR_DIR_C != 0.340 || d * MOTOR_DIR_D != 0.340)
                    settled_ms = -1;
                else if (settled_ms < 0)
                    settled_ms = i * CTRL_PERIOD_US / 1000;
            }
            assert(settled_ms >= 0 && settled_ms <= 60);
            for (int i = 0; i < 100; ++i) tick(35);
            for (int mm = 34; mm >= 0; --mm) {
                tick(mm); // -200 mm/s toward center
                if ((mm == 10 || mm == 5 || mm == 0) && !Serial2.frames.empty()) {
                    assert((motor.lastLeft() - motor.lastRight()) * sign < 0);
                    assert(motor.lastLeft() > 0 && motor.lastRight() > 0);
                }
            }
        }
    }
}

static void testSkewedLaunch() {
    const auto tick = [](Fsm& fsm, uint8_t mask) {
        return fsm.update(analyzeMask(mask), IR_NO_TARGET, IR_NO_TARGET, CTRL_PERIOD_US * 1e-6f);
    };
    for (bool right : {false, true}) {
        const uint8_t single = right ? 0x10 : 0x08; // ±5 mm
        const uint8_t pair = right ? 0x30 : 0x0c;   // ±10 mm
        Fsm fsm;
        fsm.reset();
        for (int i = 0; i < 410; ++i) tick(fsm, right ? 0xf8 : 0x1f);
        assert(fsm.state() == Fsm::ST_START_CLEAR);
        for (int i = 0; i < 8; ++i) tick(fsm, 0);
        for (int i = 0; i < 12000; ++i) {
            const auto cmd = tick(fsm, (i / 10) % 2 ? single : pair);
            if (i >= 19) assert(fsm.state() == Fsm::ST_TRACK);
            // While converging, D can momentarily make the other side faster.
            assert((cmd.left >= 340 || cmd.right >= 340) && cmd.left > 0 && cmd.right > 0);
        }
        for (int i = 0; i < 80; ++i) {
            const auto cmd = tick(fsm, 0x18);
            if (i >= 60) assert(cmd.left == 340 && cmd.right == 340);
        }
    }
    std::puts("PASS: ±5/10 mm for 60 s, TRACK in 100 ms on both sides, straight 340/340");

    for (uint8_t glitch : {0x00, 0x3c}) {
        Fsm fsm;
        fsm.reset();
        for (int i = 0; i < 410; ++i) tick(fsm, 0xff);
        int elapsed = 0;
        while (fsm.state() == Fsm::ST_START_CLEAR && elapsed < 4100) {
            tick(fsm, elapsed % 50 == 45 ? glitch : 0x30);
            elapsed += 5;
        }
        std::printf("launch glitch 0x%02x: %s after %d ms\n", glitch, fsm.stateName(), elapsed);
        std::fflush(stdout);
        assert(fsm.state() == Fsm::ST_TRACK && elapsed <= 150);
    }

    for (const uint8_t reset : {0x1f, 0xff}) {
        Fsm fsm;
        fsm.reset();
        for (int i = 0; i < 410; ++i) tick(fsm, 0xff);
        for (int i = 0; i < 19; ++i) tick(fsm, 0x0c);
        tick(fsm, reset);
        for (int i = 0; i < 19; ++i) tick(fsm, 0x0c);
        assert(fsm.state() == Fsm::ST_START_CLEAR);
        tick(fsm, 0x0c);
        assert(fsm.state() == Fsm::ST_TRACK);
    }
}

static void testFinishArmsAfterLeavingStart() {
    constexpr unsigned tick_ms = CTRL_PERIOD_US / 1000;
    constexpr uint8_t center = 0x18;
    Fsm fsm;
    const auto feed = [&fsm](uint8_t mask, unsigned ms) {
        const auto line = analyzeMask(mask);
        Fsm::Cmd cmd{};
        for (unsigned elapsed = 0; elapsed < ms; elapsed += tick_ms) {
            cmd = fsm.update(line, IR_NO_TARGET, IR_NO_TARGET, tick_ms * 0.001f);
        }
        return cmd;
    };

    for (bool diagonal : {false, true}) {
        fsm.reset();
        feed(0xff, ARM_WAIT_MS + 300);
        feed(center, 1000);
        assert(fsm.state() == Fsm::ST_TRACK);

        // The first run saw split black groups. A sweep can combine them into six hits.
        feed(0x1b, 30);  // r0, r1, r3, r4
        feed(0xd8, 30);  // r3, r4, r6, r7
        assert(fsm.state() == Fsm::ST_TRACK && "an early split sweep must not end the run");

        // The second run sampled r0-r4 plus r7. Hold the pattern across the time gate.
        feed(0x9f, LINE_FOLLOW_FINISH_ARM_MS);
        assert(fsm.state() == Fsm::ST_TRACK
               && "an early broad mark must stay excluded until the main line is reacquired");

        feed(center, 50);
        feed(0x9f, 30);
        feed(center, 50);
        feed(0x9f, 30);
        assert(fsm.state() == Fsm::ST_TRACK && "interrupted narrow readings must not arm the finish");

        feed(center, 120);
        feed(0xff, tick_ms);
        assert(fsm.state() == Fsm::ST_TRACK && "one isolated wide frame must not stop the car");
        feed(center, 30);
        if (diagonal) feed(0x1b, 30);
        const auto finish = feed(diagonal ? 0xd8 : 0xff, 30);
        assert(fsm.state() == Fsm::ST_FINISH && finish.left == 0 && finish.right == 0
               && "a confirmed finish must stop after the start is cleared");
        const auto after_finish = feed(center, 100);
        assert(after_finish.left == 0 && after_finish.right == 0 && fsm.finished());
    }
}

static void checkSearchFrame(bool right, int outside, int inside) {
    double a, b, c, d;
    assert(std::sscanf(Serial2.frames.back().c_str(), "$Car_Pwm:%lf,%lf,%lf,%lf!", &a, &b, &c, &d) == 4);
    assert(a * MOTOR_DIR_A == c * MOTOR_DIR_C && b * MOTOR_DIR_B == d * MOTOR_DIR_D);
    const int left_pwm = std::lround(a * MOTOR_DIR_A * 1000);
    const int right_pwm = std::lround(b * MOTOR_DIR_B * 1000);
    std::printf("search UART L=%d R=%d %s\n", left_pwm, right_pwm, Serial2.frames.back().c_str());
    std::fflush(stdout);
    assert(left_pwm == (right ? outside : inside) && right_pwm == (right ? inside : outside));
}

static void testEdgeLineRecovery() {
    constexpr unsigned tick_ms = CTRL_PERIOD_US / 1000;
    for (const uint8_t mask : {uint8_t{0x03}, uint8_t{0xc0}}) {
        Fsm fsm;
        fsm.reset();
        Motor motor;
        motor.begin();
        const auto feed = [&fsm, &motor](const LineInfo& line, unsigned duration) {
            Fsm::Cmd cmd{};
            for (unsigned elapsed = 0; elapsed < duration; elapsed += tick_ms) {
                mock_us += CTRL_PERIOD_US;
                cmd = fsm.update(line, IR_NO_TARGET, IR_NO_TARGET, CTRL_PERIOD_US * 1e-6f);
                motor.set(cmd.left, cmd.right, fsm.state() == Fsm::ST_TRACK || fsm.state() == Fsm::ST_LOST);
            }
            return cmd;
        };
        feed(analyzeMask(0xff), ARM_WAIT_MS + 300);
        feed(analyzeMask(0x18), 4200); // Beyond the special start retry window.
        const auto edge = analyzeMask(mask);
        feed(edge, 100);
        assert(fsm.state() == Fsm::ST_TRACK);

        const auto white = analyzeMask(0);
        const int direction = edge.pos_mm > 0.0f ? 1 : -1;
        const auto brief_gap = feed(white, tick_ms);
        assert(fsm.state() == Fsm::ST_TRACK && brief_gap.left + brief_gap.right > 0);
        feed(white, 55);
        assert(fsm.state() == Fsm::ST_TRACK && "a 60 ms white gap must preserve tracking");
        feed(white, tick_ms);
        assert(fsm.state() == Fsm::ST_LOST);
        const auto cmd = feed(white, 100);
        assert(cmd.left == direction * SEARCH_STEER && cmd.right == -cmd.left);
        checkSearchFrame(direction > 0, 370, -370);

        feed(white, 1000); // Still turning toward the line 1.1 s into LOST.
        checkSearchFrame(direction > 0, 380, -360);
        assert(fsm.state() == Fsm::ST_LOST);

        feed(analyzeMask(0x18), tick_ms);
        assert(fsm.state() == Fsm::ST_LOST && "a distant reacquisition must be confirmed");
        feed(analyzeMask(0x18), tick_ms);
        assert(fsm.state() == Fsm::ST_TRACK);
        feed(edge, 100); // Confirm the fresh jump from the center back to the edge.
        const auto next_gap = feed(white, tick_ms);
        assert(fsm.state() == Fsm::ST_TRACK && next_gap.left + next_gap.right > 0);
        feed(white, 60 + 1450);
        checkSearchFrame(direction > 0, 380, -360);
        // A distant candidate right at the deadline must get its confirmation frames.
        const auto pending = feed(analyzeMask(0x18), tick_ms);
        assert(fsm.state() == Fsm::ST_LOST && (pending.left - pending.right) * direction > 0);
        feed(analyzeMask(0x18), tick_ms);
        assert(fsm.state() == Fsm::ST_TRACK);
        feed(edge, 100);
        feed(white, 65 + 1450);
        checkSearchFrame(direction > 0, 380, -360);
        const auto flipped = feed(white, tick_ms);
        assert((flipped.left - flipped.right) * direction < 0);
        const auto late_noise = feed(analyzeMask(0x18), tick_ms);
        assert((late_noise.left - late_noise.right) * direction < 0);
        feed(white, 490);
        checkSearchFrame(direction < 0, 380, -360);
        feed(white, 850);
        assert(fsm.state() == Fsm::ST_LOST);
        feed(white, tick_ms);
        assert(fsm.finished() && !Serial2.moving);
    }
}

static void testSearchWithJitter() {
    Fsm fsm;
    fsm.reset();
    const auto tick = [&fsm](uint8_t mask, int us) {
        return fsm.update(analyzeMask(mask), IR_NO_TARGET, IR_NO_TARGET, us * 1e-6f);
    };
    for (int i = 0; i < 420; ++i) tick(0xff, 5000);
    for (int i = 0; i < 820; ++i) tick(0x18, 5000);
    for (int i = 0; i < 30; ++i) tick(0xc0, 5000);
    for (int i = 0; i < 12 && fsm.state() == Fsm::ST_TRACK; ++i) tick(0, 5100);
    assert(fsm.state() == Fsm::ST_LOST);
    int elapsed = 0;
    while (true) {
        const int us = elapsed % 2 ? 5351 : 5021;
        if (elapsed + us > 1450000) break;
        const auto cmd = tick(0, us);
        elapsed += us;
        assert(cmd.left > cmd.right);
    }
    const auto cmd = tick(0x18, 5400);
    assert(fsm.state() == Fsm::ST_LOST && cmd.left > cmd.right);
    tick(0x18, 5400);
    assert(fsm.state() == Fsm::ST_TRACK);
}

static void testMovingRecovery() {
    Fsm fsm;
    fsm.reset();
    auto feed = [&](uint8_t mask, int frames = 1) {
        Fsm::Cmd cmd{};
        while (frames-- > 0)
            cmd = fsm.update(analyzeMask(mask), IR_NO_TARGET, IR_NO_TARGET, CTRL_PERIOD_US * 1e-6f);
        return cmd;
    };
    feed(0xff, 410);
    feed(0x18, 900);
    feed(0x80, 40);
    const auto edge = feed(0, 12);
    assert(fsm.state() == Fsm::ST_TRACK && edge.left == 420 && edge.right == -340);
    feed(0);
    assert(fsm.state() == Fsm::ST_LOST);
    for (uint8_t mask : {0x80, 0x00, 0x10, 0x3c, 0x18, 0x81, 0xff, 0x01, 0x20}) {
        feed(mask);
        assert(fsm.state() == Fsm::ST_LOST && "one hit, split, broad stripe or implausible jump");
    }
    // +35 before loss, then +15 -> +5 moving across the bar in one control interval.
    const auto neutral = feed(0x10);
    assert(fsm.state() == Fsm::ST_TRACK && neutral.left == 0 && neutral.right == 0);
    assert(fsm.tracker().lastErr() == 5);
    const auto resumed = feed(0x10);
    assert(resumed.left > resumed.right && resumed.right > 0);
    feed(0x80, 40);
    feed(0, 25);
    feed(0x80);
    assert(fsm.state() == Fsm::ST_LOST);
    const auto same_edge = feed(0xc0);
    assert(fsm.state() == Fsm::ST_TRACK && same_edge.left > 0 && same_edge.right < 0);
    feed(0, 25);
    feed(0x04);
    const auto opposite = feed(0x02);
    assert(fsm.state() == Fsm::ST_TRACK && opposite.left == 0 && opposite.right == 0);
    assert(fsm.tracker().lastErr() == -25);
}

static std::string getLog() {
    Serial.frames.clear();
    execCmd("get");
    std::string text;
    for (const auto& frame : Serial.frames) text += frame;
    return text;
}

static std::string logRow(const std::string& text, const char* prefix) {
    const auto pos = text.find(prefix);
    assert(pos != std::string::npos);
    return text.substr(pos, text.find('\n', pos) - pos);
}

static void testLegacyLog() {
    // C's two 56-byte summaries. No event data exists for these runs.
    uint32_t old[28]{};
    old[0] = 31741;
    old[14] = 31652;
    Preferences prefs;
    prefs.begin("line-log", false);
    prefs.putBytes("runs2", old, sizeof(old));
    prefs.end();
    const auto text = getLog();
    assert(text.find("# run1 FINISH ms=31741 ") != std::string::npos);
    assert(text.find("# run2 FINISH ms=31652 ") != std::string::npos);
    assert(text.find("# idx,") == std::string::npos);
}

static void testLostStatistics() {
    Fsm fsm;
    Motor motor;
    RunLog log;
    fsm.reset();
    motor.begin();
    auto feed = [&](uint8_t mask, int ms) {
        const auto line = analyzeMask(mask);
        for (int i = 0; i < ms && !fsm.finished(); i += 5) {
            mock_us += 5000;
            const auto before = fsm.state();
            const auto cmd = fsm.update(line, IR_NO_TARGET, IR_NO_TARGET, CTRL_PERIOD_US * 1e-6f);
            motor.set(cmd.left, cmd.right, fsm.state() == Fsm::ST_TRACK || fsm.state() == Fsm::ST_LOST);
            const auto writes = mockBlobWrites();
            log.sample(before, fsm, line, motor, V_BASE_DEFAULT);
            assert(mockBlobWrites() == writes + (fsm.finished() ? 1 : 0));
            if (fsm.finished()) assert(!Serial2.moving);
        }
    };
    feed(0xff, 2000);
    feed(0x18, 4500);
    feed(0, 60); // no LOST
    feed(0x18, 40);
    feed(0, 100);  // LOST from 4665 to 4710
    feed(0x18, 100);
    feed(0, 200);  // LOST from 4865 to 5010
    feed(0x18, 100);
    feed(0x18, LINE_FOLLOW_FINISH_ARM_MS);
    feed(0xff, 30);
    assert(fsm.finished());
    log = RunLog{};
    const auto text = getLog();
    const auto saved = logRow(text, "# run1 ");
    assert(saved.find("lost_ms=190 ") != std::string::npos);
    assert(saved.find("lost_cnt=2 max_lost_ms=145 max_lost_at_ms=4865") != std::string::npos);
    assert(text.find("# idx,t_ms,dur_ms,last_pos,rec_pos,pre_l,pre_r,dir\n"
                     "# 1,4665,45,0.0,0.0,340,340,+1\n# 2,4865,145,0.0,0.0,340,340,+1\n") != std::string::npos);
    assert(text.find("diff_flips=0 near_flips=0 zero_five=0") != std::string::npos);

    fsm.reset();
    feed(0xff, 2000);
    feed(0x18, 3000);
    feed(0x10, 200);
    feed(0x18, 200);
    feed(0x08, 200);
    feed(0x0c, 100);
    feed(0x04, 100);
    feed(0x01, 300);
    feed(0x80, 5); // rejected jump just before the white gap
    feed(0, 65);
    feed(0x20, 5);
    feed(0x10, 5);
    assert(fsm.state() == Fsm::ST_TRACK);
    for (int i = 1; i < 50; ++i) {
        feed(0x18, 100);
        feed(0, 65);
        feed(0x18, 10);
    }
    feed(0x18, LINE_FOLLOW_FINISH_ARM_MS);
    feed(0xff, 30);
    assert(fsm.finished());
    log = RunLog{};
    const auto detail = getLog();
    assert(logRow(detail, "# run1 ").find("lost_cnt=50 ") != std::string::npos);
    assert(logRow(detail, "# run2 ").find("lost_cnt=2 ") != std::string::npos);
    assert(detail.find("# lost_events run=1 count=48 dropped=2") != std::string::npos);
    assert(detail.find("# 1,4170,10,-35.0,5.0,-340,420,-1\n") != std::string::npos);
    assert(detail.find("# 48,") != std::string::npos && detail.find("# 49,") == std::string::npos);
    assert(detail.find("# 1,4665,") == std::string::npos);
    unsigned track, flips, near, transitions;
    double bins[6];
    const auto stats = logRow(detail, "# track1 ");
    assert(std::sscanf(stats.c_str(), "# track1 track_ms=%u diff_flips=%u near_flips=%u zero_five=%u "
                       "pos_pct[0,5,10,15,>=20,unknown]=%lf,%lf,%lf,%lf,%lf,%lf",
                       &track, &flips, &near, &transitions, &bins[0], &bins[1], &bins[2],
                       &bins[3], &bins[4], &bins[5]) == 10);
    assert(flips >= near && near > 0 && transitions >= 3);
    double sum = 0;
    for (double pct : bins) { assert(pct > 0); sum += pct; }
    assert(fabs(sum - 100) < 0.04);
    // Percentages are printed to 0.01%, so the rounding error scales with track time.
    assert(fabs(bins[5] * track / 100 - 3010) <= track * 0.00005 + 0.001);
    std::printf("%s\n", stats.c_str());

    // The final TRACK tick falls between UART transmissions while the inner wheel ramps down.
    fsm.reset();
    motor.begin();
    feed(0xff, 2000);
    feed(0x18, 3000);
    feed(0x03, 15);
    feed(0, 60);
    assert(fsm.state() == Fsm::ST_TRACK && motor.lastLeft() != motor.sentLeft());
    const int left = motor.sentLeft(), right = motor.sentRight();
    feed(0, 5);
    assert(fsm.state() == Fsm::ST_LOST && motor.sentLeft() != left);
    feed(0x18, 50);
    feed(0x18, LINE_FOLLOW_FINISH_ARM_MS);
    feed(0xff, 30);
    assert(fsm.finished());
    const auto last = getLog();
    assert(last.find("# 1,3080,10,-30.0,0.0," + std::to_string(left) + "," +
                     std::to_string(right) + ",-1\n") != std::string::npos);
    assert(last.find("# 2,") == std::string::npos);
    std::puts("PASS: moving sweep, single-frame rejection and persisted LOST statistics");
}

static void testShadowTracking() {
    Fsm fsm;
    fsm.reset();
    constexpr unsigned tick_ms = CTRL_PERIOD_US / 1000;
    const auto feed = [&fsm](uint8_t mask, unsigned duration) {
        auto line = analyzeMask(mask);
        Fsm::Cmd cmd{};
        for (unsigned elapsed = 0; elapsed < duration; elapsed += tick_ms) {
            cmd = fsm.update(line, IR_NO_TARGET, IR_NO_TARGET, tick_ms * 0.001f);
        }
        return cmd;
    };
    feed(0xff, ARM_WAIT_MS + 300);
    const auto straight = feed(0x18, 320);
    assert(fsm.state() == Fsm::ST_TRACK && straight.left > 0 && straight.left == straight.right);

    const auto split = feed(0x98, 50);
    assert(split.left == straight.left && split.right == straight.right
           && "a separated dark probe must not pull the track position away from a nearby pair");
    const auto jump = feed(0x80, 2 * tick_ms);
    assert(jump.left == straight.left && jump.right == straight.right
           && "a short jump to the outer probe must not trigger a turn");
    const auto confirmed = feed(0x80, tick_ms);
    assert(confirmed.left != confirmed.right && "a persistent clean observation must be accepted");
    feed(0x18, 80);

    const auto wide = feed(0x3c, 250);
    assert(!fsm.trackLimited() && wide.left == straight.left && wide.right == straight.right);
    const auto slow = feed(0x3e, 100);
    assert(fsm.trackLimited());
    assert(slow.left > 0 && slow.left == slow.right && slow.left < straight.left);
    const auto stopped = feed(0x3e, 130);
    assert(fsm.state() == Fsm::ST_TRACK && stopped.left == 0 && stopped.right == 0);
    const auto resumed = feed(0x18, 80);
    assert(!fsm.trackLimited());
    assert(resumed.left == straight.left && resumed.right == straight.right);
}

int main() {
    testLegacyLog();
    testSkewedLaunch();
    testEdgePairRejectsOppositeSingleton();
    testSharpTurnDifferential();
    testTurnTransition();
    testTransientSteer();
    testStraightAndReturn();
    testDerivativeDampsReturnAndMotorMapsDeadzone();
    testTrackingSlewAndUartReversal();
    testReturnFrames();
    testFinishArmsAfterLeavingStart();
    testEdgeLineRecovery();
    testSearchWithJitter();
    testMovingRecovery();
    testShadowTracking();
    const uint8_t center = 0x18;
    constexpr int cruise_pwm = static_cast<int>(V_BASE_DEFAULT * MOTOR_MAX_PWM + 0.5f);
    constexpr float max_gentle_difference_ratio = 160.0f / 700.0f;
    constexpr int gentle_difference_limit = static_cast<int>(cruise_pwm * max_gentle_difference_ratio + 0.5f);
    mock_gray = center;
    mock_gpio[PIN_BTN] = HIGH;
    mock_gpio[PIN_IR_L] = mock_gpio[PIN_IR_R] = HIGH;
    setup();
    for (int i = 0; i < 500; ++i) {
        const int level = ((millis() + CTRL_PERIOD_US / 1000) / 120) & 1;
        advance(5);
        assert(mock_gpio[PIN_LED] == level);
    }
    assert(!Serial2.moving && "a narrow line must not trigger automatic start");

    mock_gray = 0;
    advance(2300);
    assert(!Serial2.moving && "a white surface at startup must not cause blind driving");

    mock_gray = 0x0f;
    advance(2300);
    assert(!Serial2.moving && "four black channels must not trigger automatic start");

    mock_gray = 0x1f;
    mock_gpio[PIN_IR_L] = mock_gpio[PIN_IR_R] = LOW;
    advance(1300);
    assert(!Serial2.moving && "five black channels must stay on the stripe before starting");
    mock_gray = 0x0f;
    advance(50);
    mock_gray = 0xf8;
    advance(1300);
    assert(!Serial2.moving && "dropping to four black channels must restart the confirmation");
    mock_gray = 0x3f;
    advance(250);
    mock_gray = 0x1f;
    advance(500);
    assert(Serial2.moving && "at least five black channels for two seconds must start the car");
    advance(650);
    assert(Serial2.moving && g_motor.lastLeft() == cruise_pwm && g_motor.lastRight() == cruise_pwm
           && "auto-start must request the configured straight output");
    advance(250);
    assert(g_motor.lastLeft() == cruise_pwm && g_motor.lastRight() == cruise_pwm
           && "both sides must continue driving on the start stripe");

    mock_gray = center;
    advance(50);
    mock_gray = 0xff;
    advance(100);
    assert(Serial2.moving && "a return to black while clearing the starting stripe must not stop the car");

    mock_gray = GRAY_REVERSED ? 0x03 : 0xc0;
    advance(80);
    assert(g_motor.lastLeft() > g_motor.lastRight()
           && "an off-center narrow line immediately after the start stripe must steer the car");

    mock_gray = center;
    for (int i = 0; i < 130; ++i) {
        advance(5);
        assert(mock_gpio[PIN_LED] == LOW);
    }
    assert(Serial2.moving && g_motor.lastLeft() == cruise_pwm && g_motor.lastRight() == cruise_pwm
           && "the centered track must drive all four wheels at the configured straight output");

    mock_gray = GRAY_REVERSED ? 0x08 : 0x10;
    advance(650);
    assert(g_motor.lastLeft() > cruise_pwm && g_motor.lastRight() > 0 && g_motor.lastRight() < cruise_pwm
           && "a gentle right bend must accelerate the outside and keep the inside turning slowly forward");
    assert(g_motor.lastLeft() - g_motor.lastRight() <= gentle_difference_limit
           && "a small offset must produce a gentle PWM difference");
    mock_gray = GRAY_REVERSED ? 0x10 : 0x08;
    advance(650);
    assert(g_motor.lastRight() > cruise_pwm && g_motor.lastLeft() > 0 && g_motor.lastLeft() < cruise_pwm
           && "a gentle left bend must accelerate the outside and keep the inside turning slowly forward");

    const int16_t left_before_gap = g_motor.lastLeft();
    const int16_t right_before_gap = g_motor.lastRight();
    mock_gray = 0;
    advance(35);
    assert(g_motor.lastLeft() == left_before_gap && g_motor.lastRight() == right_before_gap
           && "a brief all-white gap must preserve the single-sensor bend output");

    mock_gray = center;
    advance(650);
    assert(g_motor.lastLeft() == cruise_pwm && g_motor.lastRight() == cruise_pwm
           && "straight following must restore the configured straight output to both sides");

    mock_gray = GRAY_REVERSED ? 0x01 : 0x80;
    advance(650);
    assert(g_motor.lastLeft() > cruise_pwm && g_motor.lastRight() < 0
           && "sharp line to the right must drive left forward and reverse right");
    assertBothOutsideWheelsDrive(true);
    mock_gray = GRAY_REVERSED ? 0x80 : 0x01;
    advance(650);
    assert(g_motor.lastRight() > cruise_pwm && g_motor.lastLeft() < 0
           && "sharp line to the left must drive right forward and reverse left");
    assertBothOutsideWheelsDrive(false);

    mock_gray = 0;
    advance(200);
    assert(Serial2.moving && "a short loss must allow time to find the line again");
    mock_gray = center;
    advance(LINE_FOLLOW_FINISH_ARM_MS);
    assert(g_motor.lastLeft() > 0 && g_motor.lastLeft() == g_motor.lastRight());

    mock_gray = 0xff;
    advance(5);
    assert(Serial2.moving && "one all-black reading after the start must not stop the car");
    mock_gray = center;
    advance(50);
    mock_gray = 0xff;
    advance(30);
    assert(!Serial2.moving && "the confirmed finish stripe must stop the motors");
    advance(2500);
    assert(!Serial2.moving && "the car must stay stopped on the all-black finish stripe");
    assert(mock_gpio[PIN_LED] == HIGH);
    g_run_log = RunLog{};  // Discard RAM before querying the saved run.
    const auto history = getLog();
    const auto first = logRow(history, "# run1 ");
    assert(history.find("# run2 FINISH ms=31741 ") != std::string::npos);
    assert(history.find("# track2 ") == std::string::npos);
    assert(first.find("# run1 FINISH ") == 0 && first.find("base_pwm=340 ") != std::string::npos);
    assert(first.find("cruise_ms=0 ") == std::string::npos && first.find("near_n=0 ") == std::string::npos);
    mock_gray = center;
    advance(650);
    assert(!Serial2.moving && "moving off the finish stripe must not restart the car");

    mock_gray = 0xff;
    execCmd("start");
    advance(2300);
    assert(Serial2.moving);
    mock_gray = center;
    advance(650);
    mock_gray = 0;
    advance(2200);
    assert(Serial2.moving && "an early line loss must allow the full startup retry window");
    advance(1300);
    assert(!Serial2.moving && "a sustained loss must stop the motors");
    mock_gray = 0xff;
    advance(2500);
    assert(!Serial2.moving && "all black must not restart a run after a line-loss stop");
    assert(getLog().find(",NA,") != std::string::npos);

    execCmd("start");
    advance(2300);
    assert(Serial2.moving);
    advance(2500);
    assert(Serial2.moving && "the vehicle must still drive past the old start timeout");
    advance(1000);
    assert(!Serial2.moving && "remaining on a black surface after starting must time out after the retry window");
    g_run_log = RunLog{};
    const auto timeout_log = getLog();
    const auto newest = logRow(timeout_log, "# run1 ");
    assert(newest.find("# run1 START_TIMEOUT ") == 0);
    assert(newest.find("lost_cnt=0 max_lost_ms=0") != std::string::npos);
    assert(timeout_log.find("# lost_events run=1 count=0 dropped=0") != std::string::npos);
    assert(timeout_log.find(",NA,") == std::string::npos);
    const auto timeout = logRow(timeout_log, "# run2 FINISH ");
    const auto stats = timeout.find("lost_cnt=1 max_lost_ms=");
    assert(stats != std::string::npos);
    unsigned longest = 0, total = 0;
    assert(std::sscanf(timeout.c_str()+stats, "lost_cnt=1 max_lost_ms=%u", &longest) == 1);
    assert(std::sscanf(timeout.c_str()+timeout.find("lost_ms="), "lost_ms=%u", &total) == 1);
    assert(longest == total && longest >= LINE_FOLLOW_LOST_GIVEUP_MS);

    execCmd("start");
    advance(2300);
    mock_gray = 0;
    advance(2500);
    assert(Serial2.moving && "white during launch must not end the attempt before four seconds");
    advance(1000);
    assert(!Serial2.moving && "a launch with no narrow line must stop after the retry window");

    mock_gray = 0xff;
    execCmd("start");
    advance(2300);
    assert(Serial2.moving);
    pressBoot();
    assert(!Serial2.moving && "BOOT must stop the car");
    advance(2500);
    assert(!Serial2.moving && "BOOT stop must stay latched even when all sensors remain black");
    execCmd("test b 1000");
    advance(900);
    assert(g_motor.lastRight() == 1000 && g_motor.lastLeft() == 0);
    advance(150);
    assert(!Serial2.moving);
    execCmd("test b -1000");
    advance(900);
    assert(g_motor.lastRight() == -1000 && g_motor.lastLeft() == 0);
    advance(150);
    execCmd("test b 1001");
    advance(50);
    assert(!Serial2.moving && g_test_channel >= 4);
    testLostStatistics();
    std::puts("PASS: five-channel auto-start, graded left/right turns, automatic finish stop, and latched stops");
}
