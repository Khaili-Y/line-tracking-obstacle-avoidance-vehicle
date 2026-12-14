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
    assert(!range.ready());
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
    assert(range.ready());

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
    assert(!range.ready());
    mockInputEdge(PIN_IR_R, HIGH);
    range.poll();
    assert(!range.ready() && !mock_interrupts[PIN_IR_R].handler);
    mockInputEdge(PIN_IR_R, LOW);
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

static Fsm::Cmd ticks(Fsm& fsm, int n, int mask = 0, float left = IR_NO_TARGET, float right = IR_NO_TARGET) {
    Fsm::Cmd out{};
    while (n--) out = fsm.update(maskLine(mask), left, right, 0.005f);
    return out;
}

static void checkTimedTurns() {
    for (int side : {-1, 1}) {
        Fsm fsm;
        enterTrack(fsm);
        const auto p = fsm.avoider().params;
        auto cmd = ticks(fsm, 1, 0x18, 270);
        assert(cmd.left == 230 && cmd.right == 230 && fsm.trackLimited());
        cmd = ticks(fsm, 1, 0x18, 100, 210);
        assert(!cmd.left && !cmd.right && fsm.state() == Fsm::ST_TRACK);
        cmd = ticks(fsm, 1, 0x18, 75);
        assert(!cmd.left && !cmd.right);
        cmd = fsm.update(maskLine(0x18), 9999, 9999, 0.005f, false);
        assert(!cmd.left && !cmd.right);
        cmd = ticks(fsm, 1, 0x18, side < 0 ? 180 : 9999, side > 0 ? 180 : 9999);
        assert((cmd.right - cmd.left) * side == 200);
        cmd = ticks(fsm, p.t1 / 5 - 1);
        assert(fsm.avoider().phase() == Avoider::PH_OUT && cmd.left > 0 && cmd.right > 0);
        // A new hazard on the destination side freezes the maneuver and cannot flip its direction.
        cmd = ticks(fsm, 60, 0, side > 0 ? 180 : 9999, side < 0 ? 180 : 9999);
        assert(!cmd.left && !cmd.right && fsm.avoider().phase() == Avoider::PH_OUT);
        cmd = ticks(fsm, 1);
        assert((cmd.left - cmd.right) * side == 200 && fsm.avoider().phase() == Avoider::PH_ALIGN);
        cmd = ticks(fsm, p.t2 / 5, 0x18);
        assert(fsm.avoider().phase() == Avoider::PH_PASS && cmd.left == 280 && cmd.right == 280);
        ticks(fsm, p.t3 / 5 - 1, 0x18);
        assert(fsm.avoider().phase() == Avoider::PH_PASS);
        cmd = ticks(fsm, 1);
        assert((cmd.left - cmd.right) * side == 2 * p.search);
        ticks(fsm, 15, 0x42);
        ticks(fsm, 15, side > 0 ? 0x03 : 0xc0);
        assert(fsm.avoider().phase() == Avoider::PH_SEEK);
        cmd = ticks(fsm, 1, side > 0 ? 0x80 : 0x01);
        assert((cmd.left - cmd.right) * side == 2 * (p.search / 3));
        ticks(fsm, 10, side > 0 ? 0xc0 : 0x03);
        ticks(fsm, 1, 0x18); // jump
        ticks(fsm, 11, 0x18);
        assert(fsm.avoider().phase() == Avoider::PH_SEEK);
        ticks(fsm, 1, 0x18);
        assert(fsm.avoider().phase() == Avoider::PH_CENTER);
        ticks(fsm, 35, 0x18);
        assert(fsm.state() == Fsm::ST_AVOID);
        ticks(fsm, 1, 0x18);
        assert(fsm.state() == Fsm::ST_TRACK);
        cmd = ticks(fsm, 110, 0x18, 160);
        assert(!cmd.left && !cmd.right && fsm.state() == Fsm::ST_TRACK);
        ticks(fsm, 65, 0x18);
        ticks(fsm, 1, 0x18, 160);
        assert(fsm.state() == Fsm::ST_AVOID);
    }
    puts("PASS: mirrored timed turns, range holds, line capture, settling and rearming");
}

static void checkSearchLimit() {
    Fsm fsm;
    enterTrack(fsm);
    fsm.avoider().params = {250, 120, 130, 300, 90};
    ticks(fsm, 1, 0x18, 9999, 240);
    auto cmd = ticks(fsm, 110);
    assert(cmd.left - cmd.right == 180);
    cmd = ticks(fsm, 225);
    assert(cmd.right - cmd.left == 180);
    cmd = ticks(fsm, 135);
    assert(fsm.finished() && fsm.avoider().timedOut() && !cmd.left && !cmd.right);
    cmd = ticks(fsm, 100, 0x18);
    assert(!cmd.left && !cmd.right);
    puts("PASS: one reverse sweep, timeout latches even when line returns");
}

// 同 sim/line_trial.cpp 的简化平面模型。右/左探头在距障碍 200 mm 时各触发一次，
// 只检查动作和灰度回线，不模拟回波。轮廓、前伸、死区和左右对称性均为假设。
static void checkStraightPass() {
    for (int side : {-1, 1}) for (int dead : {150, 180, 210}) {
        Fsm fsm;
        enterTrack(fsm);
        Motor motor;
        motor.begin();
        double x = 0, y = 0, heading = 0, vl = 0, vr = 0;
        auto speed = [dead](int pwm) {
            return copysign(fmax(0, abs(pwm) - dead) * 1188 / (1000 - dead), pwm);
        };
        // x 沿线向前，y 向右。先巡航一秒，最后 200 ms 进入预警区。
        for (int tick = -200; tick < 1700; ++tick) {
            mock_us += CTRL_PERIOD_US;
            int mask = 0;
            for (int j = 0; j < 8; ++j) {
                const double sensor_y = y + 82 * sin(heading) + (j - 3.5) * 10 * cos(heading);
                if (fabs(sensor_y) <= 10) mask |= 1 << j;
            }
            const float range = tick == 0 ? 200 : (tick >= -40 && tick < 0 ? 250 : IR_NO_TARGET);
            const auto cmd = fsm.update(maskLine(mask), side < 0 ? range : IR_NO_TARGET,
                                        side > 0 ? range : IR_NO_TARGET, 0.005f);
            motor.set(cmd.left, cmd.right, fsm.trackingDrive(), fsm.state() == Fsm::ST_AVOID);
            if (tick == 0) assert(fsm.state() == Fsm::ST_AVOID);
            vl += (speed(motor.sentLeft()) - vl) * 5 / 85;
            vr += (speed(motor.sentRight()) - vr) * 5 / 85;
            heading += (vl - vr) * 0.005 / 130;
            if (tick < 0) continue;
            const double c = cos(heading), s = sin(heading), u = fabs(c), w = fabs(s);
            x += 0.0025 * (vl + vr) * c;
            y += 0.0025 * (vl + vr) * s;
            // 分离轴定理，车轮包络 143×152，障碍 150×100，内缘紧贴黑线边缘。
            const double dx = 82 + 200 + 75 - x, dy = side * 60 - y;
            assert(fabs(dx) > 75 + u * 71.5 + w * 76 ||
                   fabs(dy) > 50 + w * 71.5 + u * 76 ||
                   fabs(dx*c + dy*s) > 71.5 + u * 75 + w * 50 ||
                   fabs(dy*c - dx*s) > 76 + w * 75 + u * 50);
        }
        assert(x > 82 + 200 + 150 + 71.5 && fsm.state() == Fsm::ST_TRACK && fabs(y) < 10);
    }
    puts("PASS: straight 150x100 obstacle model, mirrored passes at three assumed deadbands");
}

static void checkTuning() {
    execCmd("set t1 550");
    execCmd("set t1 0");
    execCmd("set t1 550.5");
    execCmd("set dist 250");
    execCmd("set dist 999");
    execCmd("set t2 440");
    execCmd("set t3 1900");
    execCmd("set search 95");
    execCmd("saveavoid");
    execCmd("resetavoid");
    auto& p = g_fsm.avoider().params;
    assert(p.t1 == 600 && p.dist == 220);
    assert(storeAvoidParams(false));
    assert(p.t1 == 550 && p.t2 == 440 && p.t3 == 1900 && p.dist == 250 && p.search == 95);
    execCmd("start");
    execCmd("set t2 650");
    execCmd("resetavoid");
    assert(p.t2 == 440);
    execCmd("stop");
    puts("PASS: avoidance parameter bounds, stopped-only edits and separate NVS save");
}

int main() {
    checkRanging();
    checkAvoidance();
    checkTimedTurns();
    checkSearchLimit();
    checkStraightPass();
    mock_gpio[PIN_BTN] = HIGH;
    setup();
    assert(!g_paused && !Serial2.moving && g_fsm.state() == Fsm::ST_ARM);
    assert(g_v == V_BASE_DEFAULT && g_kp == KP_DEFAULT && g_kd == KD_DEFAULT);
    mock_gray = 0x1f;
    for (int i = 0; i < 450; ++i) {
        mock_us += CTRL_PERIOD_US;
        loop();
    }
    assert(Serial2.moving && g_fsm.state() == Fsm::ST_START_CLEAR);
    mock_gpio[PIN_BTN] = LOW;
    for (int i = 0; i < 10; ++i) {
        mock_us += CTRL_PERIOD_US;
        loop();
    }
    assert(g_paused && !Serial2.moving);
    checkTuning();
    assert(g_paused && !Serial2.moving);
    execCmd("set v 0.37");
    assert(g_v == 0.37f);
    execCmd("start");
    assert(!g_paused && g_fsm.state() == Fsm::ST_ARM);
    execCmd("stop");
    assert(g_paused && !Serial2.moving);
    puts("PASS: sonar shares five-channel auto-start, BOOT stop and line speed tuning");
}
