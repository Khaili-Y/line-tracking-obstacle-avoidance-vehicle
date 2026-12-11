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
    return tracker.step(pos, 0.0f, scale, 0.005f, true);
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
    assert(near_center.left > near_center.right && near_center.left - near_center.right <= 0.065f * cruise
           && "one center-probe step must produce a small correction");

    const auto entry_right = stableTurn(20.0f);
    const auto entry_left = stableTurn(-20.0f);
    assert(entry_right.left >= 1.10f * cruise && entry_right.left <= 1.18f * cruise &&
           entry_right.right > 0 && entry_right.right <= 0.25f * cruise
           && "give the outside wheel more drive while the inside wheel slows in the bend");
    assert(entry_right.left == entry_left.right && entry_right.right == entry_left.left);

    const auto sharp_right = stableTurn(35.0f);
    const auto sharp_left = stableTurn(-35.0f);
    assert(sharp_right.left >= 1.10f * cruise && sharp_right.right <= -0.25f * cruise
           && "sustained edge error must keep the larger turning differential");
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
    const auto start = stableTurn(20.0f);
    const auto coast = stableTurn(22.0f);
    const auto reverse = stableTurn(25.0f);
    const auto tight = stableTurn(35.0f);
    assert(start.right > 0 && coast.right == 0 && reverse.right < 0 && tight.right < reverse.right);
    assert(stableTurn(30.0f).right <= -200 && "turn hard before the black line leaves the outer probes");

    constexpr float higher_test_speed = 0.70f;
    auto previous = stableTurn(0.0f, higher_test_speed);
    for (int tenth_mm = 1; tenth_mm <= 350; ++tenth_mm) {
        const float pos = tenth_mm * 0.1f;
        const auto right = stableTurn(pos, higher_test_speed);
        const auto left = stableTurn(-pos, higher_test_speed);
        assert(left.left == right.right && left.right == right.left);
        assert(right.left >= right.right && right.right <= previous.right);
        assert(previous.right - right.right <= 15 && "inner PWM must ramp through zero");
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
    assert(low.left > 60 && low.left <= 85 && low.right < 0 && low.right >= -50);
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
    for (int i = 0; i < 20; ++i) settled = steady.step(10.0f, 0.0f, 1.0f, dt, true);
    const int settled_difference = settled.left - settled.right;
    assert(settled_difference > 0);

    auto alternating = makeTracker();
    for (int i = 0; i < 20; ++i) {
        const float pos = i % 2 == 0 ? 10.0f : -10.0f;
        const auto cmd = alternating.step(pos, 0.0f, 1.0f, dt, true);
        assert(std::abs(cmd.left - cmd.right) < settled_difference
               && "alternating offsets must steer less than a sustained bend");
    }

    steady.reset();
    const auto first = steady.step(10.0f, 0.0f, 1.0f, dt, true);
    assert(first.left - first.right < settled_difference && "reset must clear the bend confirmation");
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
        const auto across_gate = feed(0x9f, 1100);
        assert(fsm.state() == Fsm::ST_TRACK && (across_gate.left != 0 || across_gate.right != 0)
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

static void testEdgeLineRecovery() {
    constexpr unsigned tick_ms = CTRL_PERIOD_US / 1000;
    for (const uint8_t mask : {uint8_t{0x03}, uint8_t{0xc0}}) {
        Fsm fsm;
        fsm.reset();
        const auto feed = [&fsm](const LineInfo& line, unsigned duration) {
            Fsm::Cmd cmd{};
            for (unsigned elapsed = 0; elapsed < duration; elapsed += tick_ms) {
                cmd = fsm.update(line, IR_NO_TARGET, IR_NO_TARGET, tick_ms * 0.001f);
            }
            return cmd;
        };
        feed(analyzeMask(0xff), ARM_WAIT_MS + 300);
        feed(analyzeMask(0x18), 200);
        const auto edge = analyzeMask(mask);
        feed(edge, 100);
        assert(fsm.state() == Fsm::ST_TRACK);

        const auto white = analyzeMask(0);
        const int direction = edge.pos_mm > 0.0f ? 1 : -1;
        for (const unsigned duration : {tick_ms, 100U}) {
            const auto cmd = feed(white, duration);
            assert(cmd.left == direction * SEARCH_STEER && cmd.right == -cmd.left);
        }
        assert(fsm.state() == Fsm::ST_LOST);

        feed(analyzeMask(0x18), tick_ms);
        assert(fsm.state() == Fsm::ST_TRACK);
        feed(edge, tick_ms);
        const auto next_gap = feed(white, tick_ms);
        assert(next_gap.left == direction * SEARCH_STEER && next_gap.right == -next_gap.left);
    }
}

int main() {
    testEdgePairRejectsOppositeSingleton();
    testSharpTurnDifferential();
    testTurnTransition();
    testTransientSteer();
    testFinishArmsAfterLeavingStart();
    testEdgeLineRecovery();
    const uint8_t center = 0x18;
    constexpr int cruise_pwm = static_cast<int>(V_BASE_DEFAULT * MOTOR_MAX_PWM + 0.5f);
    constexpr float max_gentle_difference_ratio = 160.0f / 700.0f;
    constexpr int gentle_difference_limit = static_cast<int>(cruise_pwm * max_gentle_difference_ratio + 0.5f);
    mock_gray = center;
    mock_gpio[PIN_BTN] = HIGH;
    mock_gpio[PIN_IR_L] = mock_gpio[PIN_IR_R] = HIGH;
    setup();
    advance(2500);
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
    advance(650);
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
    advance(650);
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

    execCmd("start");
    advance(2300);
    assert(Serial2.moving);
    advance(2500);
    assert(Serial2.moving && "the vehicle must still drive past the old start timeout");
    advance(1000);
    assert(!Serial2.moving && "remaining on a black surface after starting must time out after the retry window");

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
    std::puts("PASS: five-channel auto-start, graded left/right turns, automatic finish stop, and latched stops");
}
