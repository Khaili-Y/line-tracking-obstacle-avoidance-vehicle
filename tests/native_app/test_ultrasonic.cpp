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
    assert(range.sampleAgeUs(0) == 0);
    assert(range.previousMm(0) == IR_NO_TARGET);
    mock_us = left_start + US_SLOT_US - 1;
    assert(range.sampleAgeUs(0) > 90000UL);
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
    assert(range.previousMm(1) == IR_NO_TARGET);

    mock_us = left_start + 2 * US_SLOT_US;
    range.poll();
    echo(PIN_IR_L, 900);
    range.poll();
    for (int i = 0; i < 15; ++i) {
        mock_us += 5000;
        range.poll();
        assert(std::fabs(range.previousMm(0) - 171.3f) < 0.1f);
        assert(range.previousMm(1) == IR_NO_TARGET);
    }
    mock_us = left_start + 3 * US_SLOT_US;
    range.poll();
    echo(PIN_IR_R, 1400);
    range.poll();
    assert(std::fabs(range.previousMm(1) - 256.95f) < 0.1f);
    mock_us = left_start + 4 * US_SLOT_US;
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
        const Fsm::Cmd cmd = fsm.update(stripe, 140, IR_NO_TARGET, 0.005f);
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
        const Fsm::Cmd blocked = fsm.update(narrow, 140, 145, 0.005f);
        assert(fsm.state() == Fsm::ST_TRACK && blocked.left == 0 && blocked.right == 0);
        fsm.update(narrow, on_left ? 120 : IR_NO_TARGET,
                   on_left ? IR_NO_TARGET : 120, 0.005f);
        assert(fsm.state() == Fsm::ST_AVOID);
        Fsm::Cmd turn{};
        for (int i = 0; i < US_BRAKE_MS / 5; ++i)
            turn = fsm.update(narrow, IR_NO_TARGET, IR_NO_TARGET, 0.005f);
        assert(on_left ? turn.left > turn.right : turn.right > turn.left);
    }
    puts("PASS: sonar blocks launch with an obstacle, stops on ambiguous echoes and steers away on both sides");
}

static Fsm::Cmd ticks(Fsm& fsm, int n, int mask = 0, float left = IR_NO_TARGET, float right = IR_NO_TARGET) {
    Fsm::Cmd out{};
    while (n--) out = fsm.update(maskLine(mask), left, right, 0.005f);
    return out;
}

static void checkStoppedRecovery() {
    Fsm fsm;
    enterTrack(fsm);
    ticks(fsm, 1, 0x18, 9999, 120);
    assert(fsm.state() == Fsm::ST_AVOID);
    const auto hold = ticks(fsm, 1, 0x80, 130, 140);
    assert(!hold.left && !hold.right && !strcmp(fsm.stateName(), "SONAR_HOLD"));
    // 西安视频取车后的读数。即使测距刚好在这一拍清空也不能重启外轮。
    auto cmd = ticks(fsm, 1, 0xff, 366, 969);
    assert(!cmd.left && !cmd.right && fsm.state() == Fsm::ST_WAIT_LINE && !fsm.finished());
    cmd = ticks(fsm, 140, 0xff);
    assert(!cmd.left && !cmd.right && !strcmp(fsm.stateName(), "WAIT_LINE"));
    ticks(fsm, 11, 0x18);
    ticks(fsm, 1, 0);
    cmd = ticks(fsm, 11, 0x18);
    assert(!cmd.left && !cmd.right && !fsm.finished());
    cmd = ticks(fsm, 1, 0x18);
    assert(cmd.left > 0 && cmd.right > 0 && fsm.state() == Fsm::ST_TRACK);

    enterTrack(fsm);
    cmd = ticks(fsm, 140, 0x18, 150, 140);
    assert(!cmd.left && !cmd.right && !fsm.finished() && !strcmp(fsm.stateName(), "SONAR_HOLD"));
    cmd = ticks(fsm, 1, 0x18);
    assert(cmd.left > 0 && cmd.right > 0);
    for (int i = 0; i < 400; ++i) {
        cmd = fsm.update(maskLine(0x18), 9999, 9999, 0.005f, false);
        assert(!cmd.left && !cmd.right && !fsm.finished());
    }
    assert(ticks(fsm, 5, 0x18).left == 340);
    puts("PASS: pickup waits for a stable line, long blockage and stale sonar resume without reset");
}

static void checkRunRecovery() {
    Fsm fsm;
    fsm.reset();
    ticks(fsm, ARM_WAIT_MS / 5 + 1, 0xff);
    assert(fsm.state() == Fsm::ST_START_CLEAR);
    auto cmd = ticks(fsm, LINE_FOLLOW_START_RETRY_MS / 5, 0);
    assert(fsm.state() == Fsm::ST_LOST && cmd.left != cmd.right && !fsm.finished());
    for (int mask : {0x81, 0x1e}) {
        cmd = ticks(fsm, 12, 0x10); // +5 mm，0x1e 在 -10 mm，正好落在宽线宽限区
        assert(fsm.state() == Fsm::ST_TRACK && cmd.left > 0);
        cmd = ticks(fsm, 94, mask);
        assert(fsm.state() == Fsm::ST_LOST && cmd.left != cmd.right && !fsm.finished());
    }
    ticks(fsm, 20, 0x18);
    cmd = ticks(fsm, 50, 0xff);
    assert(fsm.state() == Fsm::ST_WAIT_LINE && !fsm.finished() && !cmd.left && !cmd.right);
    ticks(fsm, 15, 0x18);
    assert(fsm.state() == Fsm::ST_TRACK);
    ticks(fsm, LINE_FOLLOW_FINISH_ARM_MS / 5 + 40, 0x18);
    cmd = ticks(fsm, ALLBLACK_HOLD, 0xff);
    assert(fsm.finished() && !cmd.left && !cmd.right);
    for (bool starting : {true, false}) {
        if (starting) {
            fsm.reset();
            ticks(fsm, ARM_WAIT_MS / 5 + 1, 0xff);
        } else {
            enterTrack(fsm);
            ticks(fsm, 20, 0);
        }
        cmd = ticks(fsm, 12, 0x18, 115, 9999);
        assert(fsm.state() == Fsm::ST_WAIT_LINE && !cmd.left && !cmd.right);
        cmd = ticks(fsm, 1, 0x18, 115, 9999);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && !cmd.left && !cmd.right);
    }
    puts("PASS: startup and unclear masks recover, real finish still stops");
}

static void checkXianBend() {
    for (bool right : {true, false}) {
        Fsm fsm, clear;
        enterTrack(fsm);
        enterTrack(clear);
        assert(fsm.avoider().params.dist == 180 && fsm.avoider().params.warningMm() == 240);
        auto compare = [&](int mask, int count, int a, int b) {
            while (count--) {
                const auto cmd = fsm.update(maskLine(mask), right ? a : b, right ? b : a,
                                            0.005f, true, 305, 305);
                const auto ref = ticks(clear, 1, mask);
                assert(fsm.state() == Fsm::ST_TRACK && !fsm.trackLimited());
                assert(cmd.left == ref.left && cmd.right == ref.right);
            }
        };
        // 西安弯实测两次测距间隔约 95 ms，未记录帧保持上一灰度。
        compare(right ? 0x60 : 0x06, 20, 350, 305);
        compare(right ? 0x80 : 0x01, 19, 285, 256);
        compare(right ? 0x80 : 0x01, 21, 226, 256);
        compare(right ? 0xc0 : 0x03, 20, 214, 256);
        auto cmd = ticks(fsm, 20, 0x18, 226, 256);
        assert(cmd.left == 150 && cmd.right == 150 && fsm.trackLimited());
        cmd = ticks(fsm, 2, 0x18, right ? 181 : 9999, right ? 9999 : 181);
        assert(cmd.left > 0 && cmd.right > 0 && fsm.state() == Fsm::ST_TRACK);
        cmd = ticks(fsm, 1, 0x18, right ? 180 : 9999, right ? 9999 : 180);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && !cmd.left && !cmd.right);
        enterTrack(fsm);
        cmd = ticks(fsm, 1, 0x18, right ? 79 : 9999, right ? 9999 : 79);
        assert(!cmd.left && !cmd.right && !strcmp(fsm.stateName(), "SONAR_HOLD"));
        enterTrack(fsm);
        cmd = ticks(fsm, 40, 0x18, right ? 96 : 9999, right ? 9999 : 96);
        assert(!cmd.left && !cmd.right && !strcmp(fsm.stateName(), "SONAR_HOLD"));
        cmd = fsm.update(maskLine(0x18), right ? 90 : 9999, right ? 9999 : 90,
                         0.005f, true, right ? 96 : 9999, right ? 9999 : 96, 0);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && !cmd.left && !cmd.right);
    }
    puts("PASS: C2 on bends, 181/180 mm boundary, sudden close echo rechecked on both sides");
}

// 恢复的实车日志。按 5 ms 补齐关键帧，检查串口实际发出的轮速，包括转向残留。
static void checkYellowObstacle() {
    for (int side : {-1, 1}) {
        Fsm fsm;
        Motor motor;
        motor.begin();
        enterTrack(fsm);
        const int inside = side < 0 ? 0x04 : 0x20;
        const int edge = side < 0 ? 0x06 : 0x60;
        auto drive = [&](int n, int mask, int mm, int prev, bool protect) {
            Fsm::Cmd cmd{};
            while (n--) {
                mock_us += CTRL_PERIOD_US;
                cmd = fsm.update(maskLine(mask), side < 0 ? mm : 1177, side > 0 ? mm : 1177,
                                 0.005f, true, side < 0 ? prev : 1177, side > 0 ? prev : 1177);
                motor.set(cmd.left, cmd.right, fsm.trackingDrive(), fsm.state() == Fsm::ST_AVOID);
                if (protect) {
                    assert((cmd.left - cmd.right) * side <= 0);
                    assert((motor.sentLeft() - motor.sentRight()) * side <= 0);
                }
            }
            return cmd;
        };
        drive(40, edge, 239, 9999, false);
        assert((motor.sentLeft() - motor.sentRight()) * side > 0);
        // 9092 ms 同时全白和测得 160，20 ms 后丢回波，旧代码在 9282 ms 向障碍急打轮。
        drive(2, 0, 160, 239, true);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && fsm.avoider().side() == side);
        assert(!motor.sentLeft() && !motor.sentRight());
        drive(2, inside, 160, 239, true);
        drive(34, inside, 9999, 160, true);
        assert(fsm.avoider().phase() == Avoider::PH_PIVOT);
        drive(25, edge, 166, 9999, true);
        assert(motor.sentLeft() == -side * US_PIVOT_PWM && motor.sentRight() == side * US_PIVOT_PWM);
        drive(23, inside, 166, 9999, true);
        drive(38, edge, 169, 166, true);
        assert(fsm.avoider().waitingClear() && !motor.sentLeft() && !motor.sentRight());
        drive(40, edge, 9999, 169, true);
        assert(fsm.avoider().waitingClear());
        drive(10, edge, 717, 9999, true);
        assert(fsm.avoider().phase() == Avoider::PH_DIAGONAL);
        // 18–20 cm 禁止向近障打轮。一次空回波不能把同向急弯放出来。
        enterTrack(fsm);
        drive(40, edge, 239, 9999, false);
        drive(40, edge, 194, 239, true);
        drive(40, inside, 9999, 194, true);
        assert(fsm.state() == Fsm::ST_TRACK);
        drive(1, edge, 169, 9999, true);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && fsm.avoider().side() == side);
        enterTrack(fsm);
        drive(40, edge, 239, 9999, false);
        drive(25, 0, 194, 239, true);
        assert(fsm.state() == Fsm::ST_LOST);
        drive(20, 0, 9999, 194, true);
        assert(motor.sentLeft() * side <= 0 && motor.sentRight() * side >= 0);
        enterTrack(fsm);
        drive(40, edge, 239, 9999, false);
        drive(1, edge, 86, 9999, true);
        drive(40, edge, 9999, 86, true);
        assert(!motor.sentLeft() && !motor.sentRight() && !fsm.avoider().active());
        drive(1, edge, 166, 9999, true);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && fsm.avoider().side() == side);
    }
    puts("PASS: yellow model replay 160/empty/166/169, mirrored sign and actual sent-wheel checks");
}

static void checkCrowdedTrack() {
    for (bool right : {true, false}) {
        Fsm fsm, clear;
        // 保留之前试车档的趋势确认回归，覆盖 NVS 已保存的 270 mm 设置。
        fsm.avoider().params.dist = 270;
        enterTrack(fsm);
        enterTrack(clear);
        const int edge = right ? 0x80 : 0x01;
        const int inner = right ? 0x20 : 0x04;
        auto sense = [&](int mask, float mm, float prev, float otherPrev = IR_NO_TARGET) {
            return fsm.update(maskLine(mask), right ? 503 : mm, right ? mm : 503, 0.005f,
                              true, right ? otherPrev : prev, right ? prev : otherPrev);
        };
        // 米兰日志的关键灰度和右距，未记录帧按相邻读数补齐，同时验证镜像。
        auto compare = [&](int n, int mask, float mm, float prev) {
            while (n--) {
                const auto a = sense(mask, mm, prev), b = ticks(clear, 1, mask);
                assert(a.left == b.left && a.right == b.right && fsm.state() == Fsm::ST_TRACK);
            }
        };
        compare(40, inner, 340, 435);
        compare(1, 0, 299, 340);
        compare(39, edge, 299, 340);
        compare(40, edge, 296, 299);
        compare(40, edge, 293, 296);
        compare(40, edge, 259, 9999);
        compare(40, edge, 257, 259);
        compare(40, edge, 242, 257);
        assert(!strcmp(fsm.stateName(), "CHECK"));
        for (int i = 0; i < 39; ++i) {
            sense(0x18, 242, 257);
            assert(fsm.state() == Fsm::ST_TRACK);
        }
        sense(edge, 210, 242);
        assert(fsm.state() == Fsm::ST_AVOID);
        enterTrack(fsm);
        for (int i = 0; i < 40; ++i) {
            const auto cmd = sense(0x18, 245, 9999, 305);
            assert(cmd.left == 230 && cmd.right == 230 && !strcmp(fsm.stateName(), "CHECK_SLOW"));
        }
        sense(0x18, 9999, 245);
        assert(fsm.state() == Fsm::ST_TRACK && !fsm.trackLimited());
        sense(0x18, 251, 420);
        sense(0x18, 258, 251);
        assert(fsm.state() == Fsm::ST_TRACK);
        sense(0x18, 235, 258);
        assert(fsm.state() == Fsm::ST_AVOID);
        enterTrack(fsm);
        sense(edge, 200, 9999);
        assert(fsm.state() == Fsm::ST_AVOID);
        enterTrack(fsm);
        const auto both = ticks(fsm, 1, 0x18, 245, 260);
        assert(!both.left && !both.right && !strcmp(fsm.stateName(), "SONAR_HOLD"));
    }
    puts("PASS: Milan edge replay, mirrored single echoes, approach, urgent and two-sided holds");
}

static int toSeek(Fsm& fsm) {
    const auto& p = fsm.avoider().params;
    return int(US_BRAKE_MS + p.t1 + US_CLEAR_MS + p.gap + 2 * US_CHANGE_MS + p.t2 + p.t3) / 5;
}

// 两趟实测近距序列，镜像测试。未记录的灰度和通道清空时间为补齐的测试输入。
static void checkTimedTurns() {
    for (int side : {-1, 1}) for (int hit : {105, 53, 40, 116}) {
        Fsm fsm;
        enterTrack(fsm);
        Motor motor;
        motor.begin();
        const auto p = fsm.avoider().params;
        const int stuck = side > 0 ? 0x04 : 0x20;
        const int nearline = side > 0 ? 0x30 : 0x0c;
        auto run = [&](int n, int mask, int same = 9999, int other = 9999, int prior = 9999, bool ready = true) {
            Fsm::Cmd cmd{};
            while (n--) {
                mock_us += CTRL_PERIOD_US;
                cmd = fsm.update(maskLine(mask), side < 0 ? same : other, side > 0 ? same : other,
                                 0.005f, ready, side < 0 ? prior : 9999, side > 0 ? prior : 9999);
                motor.set(cmd.left, cmd.right, fsm.trackingDrive(), fsm.state() == Fsm::ST_AVOID);
                assert(!fsm.finished());
            }
            return cmd;
        };
        run(40, 0x18);
        assert(motor.sentLeft() > 0 && motor.sentRight() > 0);
        auto cmd = run(1, stuck, hit, 9999, 209);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && !cmd.left && !cmd.right);
        assert(!motor.sentLeft() && !motor.sentRight());
        cmd = run(US_BRAKE_MS / 5 - 1, stuck, hit);
        assert(!cmd.left && !cmd.right);
        cmd = run(1, stuck, hit);
        assert(fsm.avoider().phase() == Avoider::PH_PIVOT && cmd.left * side == -US_PIVOT_PWM);
        assert(cmd.left == -cmd.right);
        run(7, stuck, hit);
        if (hit == 40) {
            cmd = run(140, stuck, hit, 110);
            assert(!strcmp(fsm.stateName(), "SONAR_HOLD") && !cmd.left && !cmd.right);
            cmd = run(1, stuck, hit, 9999, 159, false);
            assert(!cmd.left && !cmd.right);
        }
        const int second = hit == 105 ? 9999 : hit == 116 ? 82 : 37;
        run(p.t1 / 5 - 8, stuck, second);
        assert(motor.sentLeft() == -motor.sentRight() && motor.sentRight() * side == US_PIVOT_PWM);
        cmd = run(1, stuck, second);
        assert(fsm.avoider().waitingClear() && !cmd.left && !cmd.right);
        if (hit != 105) {
            run(40, 0x18, 44);
            run(40, 0x18);
            cmd = run(140, 0x18, 35);
            assert(fsm.avoider().waitingClear() && !cmd.left && !cmd.right);
            run(30, 0x18);
            run(1, 0x18, 9999, 9999, 159, false);
        }
        cmd = run(US_CLEAR_MS / 5 - 1, stuck, 307);
        assert(fsm.avoider().waitingClear() && !cmd.left && !cmd.right);
        cmd = run(1, stuck, 307);
        assert(fsm.avoider().phase() == Avoider::PH_DIAGONAL && cmd.left == US_DIAGONAL_PWM && cmd.left == cmd.right);
        run(10, stuck); // 旧版 620 ms 时灰度仍为 04，这里必须继续斜行。
        assert(fsm.avoider().phase() == Avoider::PH_DIAGONAL);
        cmd = run(30, stuck, 53);
        assert(!cmd.left && !cmd.right && !strcmp(fsm.stateName(), "SONAR_HOLD"));
        cmd = run(p.gap / 5 - 10, 0x18);
        assert(fsm.avoider().phase() == Avoider::PH_ALIGN && !cmd.left && !cmd.right);
        cmd = run(US_CHANGE_MS / 5, 0x18);
        assert(cmd.left * side == US_PIVOT_PWM && cmd.left == -cmd.right);
        run(p.t2 / 5, 0x18);
        cmd = run(US_CHANGE_MS / 5, 0x18);
        assert(cmd.left == US_PASS_PWM && cmd.left == cmd.right);
        run(p.t3 / 5 - 1, 0x18);
        assert(fsm.avoider().phase() == Avoider::PH_PASS);
        cmd = run(1, 0);
        assert(fsm.avoider().primarySeek() && side * (cmd.left - cmd.right) == 2 * p.search);
        run(10, nearline);
        run(1, side > 0 ? 0x03 : 0xc0);
        run(11, nearline);
        assert(fsm.state() == Fsm::ST_AVOID);
        cmd = run(1, nearline);
        assert(fsm.state() == Fsm::ST_TRACK && fsm.trackingDrive());
        cmd = run(36, 0x18);
        assert(cmd.left == 340 && cmd.right == 340);
        run(63, 0x18, 110, 9999, 115);
        assert(fsm.state() == Fsm::ST_TRACK);
        cmd = run(1, 0x18, 110, 9999, 115);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && !cmd.left && !cmd.right);
    }
    puts("PASS: immediate wheel brake, signed pivots, stuck gray 04, close echoes, blocked path, rejoin and rearm both sides");
}

static void checkDeparture() {
    for (int mask : {0, 0x03, 0x18, 0x04, 0x20, 0x42}) {
        Fsm fsm;
        enterTrack(fsm);
        ticks(fsm, 1, 0x18, 308, 115);
        ticks(fsm, toSeek(fsm) - 1, mask);
        assert(fsm.avoider().phase() == Avoider::PH_PASS);
        ticks(fsm, 1, 0);
        assert(fsm.avoider().primarySeek());
    }
    Fsm fsm;
    enterTrack(fsm);
    ticks(fsm, 1, 0x18, 308, 115);
    ticks(fsm, 80, 0x18, 9999, 37);
    const auto cmd = ticks(fsm, 1, 0xff);
    assert(!cmd.left && !cmd.right && fsm.state() == Fsm::ST_WAIT_LINE);
    puts("PASS: unchanged, absent and wide line cannot cancel the bypass, pickup waits");
}

// 实车日志只记录部分帧，补齐相邻读数用于复现 06 → 02 的回线退回搜索问题。
static void checkLoggedReturn() {
    for (bool right : {true, false}) {
        Fsm fsm;
        fsm.avoider().params.dist = 270;
        enterTrack(fsm);
        ticks(fsm, 40, right ? 0x30 : 0x0c, right ? 9999 : 299, right ? 299 : 9999);
        assert(fsm.state() == Fsm::ST_TRACK);
        fsm.update(maskLine(right ? 0x20 : 0x04), right ? 9999 : 205, right ? 205 : 9999,
                   0.005f, true, right ? 9999 : 299, right ? 299 : 9999);
        assert(fsm.state() == Fsm::ST_AVOID);
        ticks(fsm, 45, right ? 0x20 : 0x04, right ? 9999 : 205, right ? 205 : 9999);
        ticks(fsm, 15, right ? 0x40 : 0x02);
        const auto& p = fsm.avoider().params;
        ticks(fsm, toSeek(fsm) - 60 - p.t3 / 5);
        assert(fsm.avoider().phase() == Avoider::PH_PASS);
        ticks(fsm, p.t3 / 5, 0);
        ticks(fsm, 10, right ? 0x20 : 0x04);
        ticks(fsm, 6, right ? 0x0c : 0x30);
        ticks(fsm, 6, right ? 0x06 : 0x60);
        ticks(fsm, 6, right ? 0x06 : 0x60);
        const auto cmd = ticks(fsm, 1, right ? 0x02 : 0x40);
        assert(right ? cmd.left < cmd.right : cmd.left > cmd.right);
        assert(fsm.state() == Fsm::ST_TRACK && fsm.trackingDrive());
        assert(fsm.lastTrackPosition() == (right ? -25.0f : 25.0f));
        // 短白缝期间仍按上一可信线位调向。再丢线时应向最后线位找，不沿用障碍侧。
        ticks(fsm, 8, 0);
        assert(fsm.state() == Fsm::ST_TRACK);
        const auto search = ticks(fsm, 6, 0);
        assert(fsm.state() == Fsm::ST_LOST);
        assert(right ? search.left < search.right : search.left > search.right);
        ticks(fsm, 2, right ? 0x04 : 0x20);
        ticks(fsm, 600, 0x18);
        assert(fsm.state() == Fsm::ST_TRACK && !fsm.finished());
    }
    puts("PASS: logged and mirrored two-to-one sensor transitions follow the actual line after avoidance");
}

// 罗马端旧日志 180 → 136 → 96 mm。后续灰度是假设输入，检查两侧的时序和方向。
static void checkWidePass() {
    for (int side : {-1, 1}) {
        Fsm fsm;
        fsm.avoider().params.dist = 120; // 兼容手动短距档，保留旧版短刹回归
        enterTrack(fsm);
        ticks(fsm, 40, 0x18, side < 0 ? 180 : 244, side > 0 ? 180 : 244);
        for (int i = 0; i < 40; ++i) {
            auto cmd = fsm.update(maskLine(0x18), side < 0 ? 136 : 9999, side > 0 ? 136 : 9999,
                                  0.005f, true, side < 0 ? 180 : 9999, side > 0 ? 180 : 9999,
                                  i * CTRL_PERIOD_US);
            assert(fsm.state() == Fsm::ST_TRACK && cmd.left == cmd.right);
            assert(cmd.left == (i < 26 ? 0 : 150));
        }
        auto cmd = fsm.update(maskLine(0x18), side < 0 ? 96 : 9999, side > 0 ? 96 : 9999,
                              0.005f, true, side < 0 ? 136 : 9999, side > 0 ? 136 : 9999, 0);
        assert(fsm.avoider().phase() == Avoider::PH_BRAKE && !cmd.left && !cmd.right);
        ticks(fsm, 50, side < 0 ? 0x0c : 0x30);
        ticks(fsm, 50, side < 0 ? 0x01 : 0x80);
        ticks(fsm, 20);
        assert(fsm.avoider().phase() == Avoider::PH_DIAGONAL);
        ticks(fsm, toSeek(fsm) - 121);
        assert(fsm.avoider().phase() == Avoider::PH_PASS);
        cmd = ticks(fsm, 1);
        assert(fsm.avoider().primarySeek() && cmd.left + cmd.right == 640);
        assert((cmd.left - cmd.right) * side == 120);
        cmd = ticks(fsm, 99);
        assert(cmd.left + cmd.right == 640 && (cmd.left - cmd.right) * side == 20);
        cmd = ticks(fsm, 1, side < 0 ? 0x01 : 0x80);
        assert(!strcmp(fsm.stateName(), "CATCH") && cmd.left + cmd.right == 560);
        assert((cmd.left - cmd.right) * side == 20);
        ticks(fsm, 12, side < 0 ? 0x03 : 0xc0);
        assert(fsm.state() == Fsm::ST_TRACK);
    }
    puts("PASS: Rome ranges and mirror, brake then approach, wider departure and gradual return");
}

static void checkSearchLimit() {
    Fsm fsm;
    enterTrack(fsm);
    fsm.avoider().params = {250, 120, 130, 300, 90, 350};
    fsm.update(maskLine(0x30), 9999, 240, 0.005f, true, 9999, 280);
    ticks(fsm, 4, 0xc0);
    auto cmd = ticks(fsm, toSeek(fsm) - 4);
    assert(cmd.left - cmd.right == 180);
    cmd = ticks(fsm, 335);
    assert(fsm.avoider().primarySeek() && cmd.left - cmd.right == 30);
    cmd = ticks(fsm, 10);
    assert(cmd.right - cmd.left == 180);
    cmd = ticks(fsm, 135);
    assert(fsm.state() == Fsm::ST_LOST && !fsm.finished() && cmd.left != cmd.right);
    cmd = ticks(fsm, LINE_FOLLOW_LOST_GIVEUP_MS / 5 + 10);
    assert(fsm.state() == Fsm::ST_WAIT_LINE && !fsm.finished() && !cmd.left && !cmd.right);
    cmd = ticks(fsm, 12, 0x18);
    assert(fsm.state() == Fsm::ST_TRACK && cmd.left > 0 && cmd.right > 0);
    puts("PASS: avoid timeout continues normal search, stable line restarts after search limit");
}

// 同 sim/line_trial.cpp 的简化平面模型。包含实测 183 mm、短距离触发和普通接近，
// 只检查动作和灰度回线，不模拟回波。轮廓、前伸、死区和左右对称性均为假设。
static void checkPass() {
    // 150×100 mm 长边朝前，或斜放时以对角线向上取整的正方形包住全部朝向。
    const double diagonal = ceil(hypot(150.0, 100.0));
    double least_tail = 1e6, least_clearance = 1e6;
    for (bool rotated : {false, true})
    for (int offset : {0, 100, 150})
    for (int side : {-1, 1}) for (int dead : {0, 50, 100, 150, 180, 210})
    for (int distance : {110, 120, 121, 130, 136, 140, 150, 159, 160, 165, 166, 169, 170, 179, 180, 181, 183, 200, 201, 230, 260, 287, 320, 410})
    for (int phase = 0; phase < (distance == 410 ? 40 : 1); ++phase) {
        Serial2.frames.clear();
        Fsm fsm;
        enterTrack(fsm);
        Motor motor;
        motor.begin();
        double x = 0, y = 0, heading = 0, vl = 0, vr = 0;
        auto speed = [dead](int pwm) {
            return copysign(fmax(0, abs(pwm) - dead) * 1188 / (1000 - dead), pwm);
        };
        // x 沿线向前，y 向右。先巡航一秒。首次探测后每 200 ms 更新一次，
        // 按车身前进量模拟距离，转出后假定目标离开视场。
        float range = IR_NO_TARGET, prior = IR_NO_TARGET;
        int trigger_tick = -1;
        // 从障碍后缘起，主线在 300 mm 内向障碍一侧偏移，然后重新平行。
        const double depth = rotated ? diagonal : 150;
        const double width = rotated ? diagonal : 100;
        const double obstacle_end = 82 + distance + depth;
        // 灰度前伸 82 mm，底盘后伸 75 mm，左右轮外沿各 76 mm。
        constexpr double nose = 82, rear = 75, half_width = 76;
        constexpr double half_length = (nose + rear) / 2, center = (nose - rear) / 2;
        bool seeking = false;
        const double target = side * offset;
        for (int tick = -200; tick < 1700; ++tick) {
            mock_us += CTRL_PERIOD_US;
            int mask = 0;
            for (int j = 0; j < 8; ++j) {
                const double sensor_y = y + 82 * sin(heading) + (j - 3.5) * 10 * cos(heading);
                const double sensor_x = x + 82 * cos(heading) - (j - 3.5) * 10 * sin(heading);
                const double line_y = target * fmin(1.0, fmax(0.0, (sensor_x - obstacle_end) / 300.0));
                if (fabs(sensor_y - line_y) <= 10) mask |= 1 << j;
            }
            if (tick >= 0 && tick % 40 == phase) {
                prior = range;
                range = trigger_tick < 0 ? distance - x : IR_NO_TARGET;
            }
            const auto cmd = fsm.update(maskLine(mask), side < 0 ? range : IR_NO_TARGET,
                                        side > 0 ? range : IR_NO_TARGET, 0.005f, true,
                                        side < 0 ? prior : IR_NO_TARGET, side > 0 ? prior : IR_NO_TARGET,
                                        ((tick + 40 - phase) % 40) * CTRL_PERIOD_US);
            motor.set(cmd.left, cmd.right, fsm.trackingDrive(), fsm.state() == Fsm::ST_AVOID);
            if (fsm.state() == Fsm::ST_AVOID && trigger_tick < 0) {
                assert(range >= US_STOP_MM && range <= fsm.avoider().params.dist);
                trigger_tick = tick;
            }
            if (tick == 0) assert((trigger_tick == 0) == (distance <= fsm.avoider().params.dist));
            // 在首次回转命令执行前量车尾最靠后的一角，计入残余偏航。
            if (!seeking && fsm.avoider().phase() == Avoider::PH_SEEK) {
                const double tail = x - rear * cos(heading) - half_width * fabs(sin(heading));
                least_tail = fmin(least_tail, tail - obstacle_end);
                assert(tail >= obstacle_end + 20);
                seeking = true;
            }
            vl += (speed(motor.sentLeft()) - vl) * 5 / 85;
            vr += (speed(motor.sentRight()) - vr) * 5 / 85;
            heading += (vl - vr) * 0.005 / 130;
            if (tick < 0) continue;
            const double c = cos(heading), s = sin(heading), u = fabs(c), w = fabs(s);
            x += 0.0025 * (vl + vr) * c;
            y += 0.0025 * (vl + vr) * s;
            // 分离轴定理，内缘紧贴 20 mm 黑线。检查车轮和包括前后伸出的保守外廓。
            auto clearance = [&](double half_len, double shift) {
                const double dx = 82 + distance + depth / 2 - x - shift * c;
                const double dy = side * (10 + width / 2) - y - shift * s;
                return fmax(fmax(fabs(dx) - depth/2 - u*half_len - w*half_width,
                                 fabs(dy) - width/2 - w*half_len - u*half_width),
                            fmax(fabs(dx*c + dy*s) - half_len - u*depth/2 - w*width/2,
                                 fabs(dy*c - dx*s) - half_width - w*depth/2 - u*width/2));
            };
            assert(clearance(71.5, 0) > 5);
            const double gap = clearance(half_length, center);
            least_clearance = fmin(least_clearance, gap);
            assert(gap > 0);
        }
        assert(trigger_tick >= 0 && seeking && x > obstacle_end + rear);
        if (offset) assert(x > obstacle_end + 300);
        assert(fsm.state() == Fsm::ST_TRACK && fabs(y - target) < 10);
    }
    printf("PASS: 4536 passes including diagonal envelope, minimum tail lead %.1f mm, separation %.1f mm\n",
           least_tail, least_clearance);
}

static void checkTuning() {
    Preferences legacy;
    assert(legacy.begin("silk-avoid", false));
    const uint16_t old[] = {295, 610, 620, 2250, 45};
    legacy.putBytes("params1", old, sizeof(old));
    legacy.end();
    assert(storeAvoidParams(false));
    assert(g_fsm.avoider().params.dist == 295 && g_fsm.avoider().params.gap == AvoidParams{}.gap);
    assert(legacy.begin("silk-avoid", false));
    const uint16_t old2[] = {120, 620, 620, 1500, 60, 280};
    legacy.putBytes("params2", old2, sizeof(old2));
    legacy.end();
    assert(storeAvoidParams(false));
    assert(g_fsm.avoider().params.t1 == 180 && g_fsm.avoider().params.gap == 500);
    assert(g_fsm.avoider().params.dist == 180 && g_fsm.avoider().params.t3 == 1800);
    assert(legacy.begin("silk-avoid", false));
    const uint16_t old3[] = {120, 180, 180, 1600, 60, 500};
    legacy.putBytes("params3", old3, sizeof(old3));
    legacy.end();
    assert(storeAvoidParams(false));
    assert(g_fsm.avoider().params.dist == 180 && g_fsm.avoider().params.t3 == 1800);
    execCmd("set gap 455");
    execCmd("set gap 851");
    execCmd("set gap -1");
    execCmd("set gap 0.5");
    execCmd("set t1 170");
    execCmd("set t1 620");
    execCmd("set t1 0");
    execCmd("set t1 550.5");
    execCmd("set dist 120");
    execCmd("set dist 119");
    assert(g_fsm.avoider().params.dist == 120);
    execCmd("set dist 250");
    execCmd("set dist 999");
    execCmd("set t2 170");
    execCmd("set t3 1900");
    execCmd("set search 95");
    execCmd("saveavoid");
    execCmd("resetavoid");
    auto& p = g_fsm.avoider().params;
    assert(p.t1 == 180 && p.dist == 180 && p.warningMm() == 240);
    assert(storeAvoidParams(false));
    assert(p.t1 == 170 && p.t2 == 170 && p.t3 == 1900 && p.dist == 250 && p.search == 95 && p.gap == 455);
    execCmd("start");
    execCmd("set t2 220");
    execCmd("resetavoid");
    assert(p.t2 == 170);
    execCmd("stop");
    puts("PASS: avoidance parameter bounds, stopped-only edits and separate NVS save");
}

int main() {
    checkRanging();
    checkAvoidance();
    checkStoppedRecovery();
    checkRunRecovery();
    checkXianBend();
    checkYellowObstacle();
    checkCrowdedTrack();
    checkTimedTurns();
    checkDeparture();
    checkLoggedReturn();
    checkSearchLimit();
    checkWidePass();
    checkPass();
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
    g_avoid_log = AvoidLog{};
    Serial.frames.clear();
    execCmd("avoidlog");
    assert(!Serial.frames.empty() && Serial.frames.front().find("triggers=0") != std::string::npos);
    assert(Serial.frames.back().find("START_CLEAR") != std::string::npos);
    puts("PASS: BOOT braking persists sonar history for disconnected runs");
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
