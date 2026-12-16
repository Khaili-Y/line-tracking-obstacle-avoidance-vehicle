#include <cassert>
#include <cstdio>
#include "main.cpp"

// This fixture sends commands only to the mock motor UART.
static LineInfo lineAt(uint8_t mask) {
    float x[GRAY_N];
    for (int i = 0; i < GRAY_N; ++i) x[i] = (mask >> i) & 1;
    return lineAnalyze(x, GRAY_PITCH_MM, false);
}

static Fsm::Cmd drive(int count, uint8_t mask, float l = IR_NO_TARGET, float r = IR_NO_TARGET,
                      bool ready = true) {
    Fsm::Cmd cmd{};
    while (count--) {
        mock_us += CTRL_PERIOD_US;
        cmd = g_fsm.update(lineAt(mask), l, r, 0.005f, ready);
        g_motor.set(cmd.left, cmd.right, g_fsm.trackingDrive(), g_fsm.state() == Fsm::ST_AVOID);
    }
    return cmd;
}

static void launch() {
    execCmd("start");
    drive(410, 0x1f, 140);
    assert(g_fsm.state() == Fsm::ST_ARM && !Serial2.moving);
    drive(405, 0x1f);
    drive(150, 0x18);
    assert(g_fsm.state() == Fsm::ST_TRACK && g_motor.sentLeft() == 340 && g_motor.sentRight() == 340);
}

static Fsm::Cmd obstacle(int side, float mm) {
    return drive(1, 0x18, side < 0 ? mm : IR_NO_TARGET, side > 0 ? mm : IR_NO_TARGET);
}

static void settings() {
    // Old sonar firmware may have stored either layout at 30 cm.
    Preferences prefs;
    assert(prefs.begin("silk-avoid", false));
    const uint16_t values[] = {300, 600, 600, 2200, 35, 140};
    prefs.putBytes("params1", values, 5 * sizeof(uint16_t));
    prefs.putBytes("params2", values, sizeof(values));
    prefs.end();
    mock_gpio[PIN_BTN] = HIGH;
    setup();
    assert(g_paused && g_fsm.state()==Fsm::ST_ARM && !Serial2.moving);
    auto& p = g_fsm.avoider().params;
    std::printf("dist=%u warn=%.0f\n", p.dist, p.warningMm());
    assert(p.dist == 150 && p.warningMm() == 230 && p.t3 == 1500);
    execCmd("stop");
    execCmd("set gap 155");
    execCmd("saveavoid");
    execCmd("resetavoid");
    assert(p.dist == 150 && p.gap == 280);
    assert(storeAvoidParams(false) && p.gap == 155 && p.dist == 150);
    assert(prefs.begin("silk-avoid", true));
    uint16_t old[6]{};
    assert(prefs.getBytes("params2", old, sizeof(old)) == sizeof(old));
    assert(old[0] == 300 && old[5] == 140);
    prefs.end();
    execCmd("resetavoid");
    execCmd("saveavoid"); // Power-on test must load the race defaults, not the tuning fixture.
    puts("PASS: 150 mm trigger, 230 mm warning and independent saved parameters");
}

static void bootStart() {
    auto feed = [](uint8_t mask, int millis) {
        mock_gray = mask;
        for (int t=0; t<millis; t+=5) {
            const auto next = g_last_us + CTRL_PERIOD_US;
            mock_us = next - 100; g_range.poll();
            mock_us = next; loop();
        }
    };
    auto click = [&](uint8_t mask) {
        mock_gpio[PIN_BTN] = LOW;
        feed(mask, 40);
        mock_gpio[PIN_BTN] = HIGH;
        feed(mask, 40);
    };
    for (uint8_t mask : {0xff,0,0x18}) {
        feed(mask, 2400);
        assert(g_paused && !Serial2.moving);
        click(mask);
        assert(!g_paused && g_fsm.state()==Fsm::ST_ARM);
        feed(mask, 1900);
        assert(!Serial2.moving);
        feed(mask, 100);
        assert(Serial2.moving && g_motor.sentLeft()>0 && g_motor.sentRight()>0);
        feed(0x18, 200);
        assert(g_fsm.state()==Fsm::ST_TRACK);
        feed(0xff, 345);
        assert(!g_fsm.finished() && Serial2.moving);
        feed(0x18, 300);
        assert(g_fsm.state()==Fsm::ST_TRACK && g_motor.sentLeft()==340);
        click(0x18);
        assert(g_paused && !Serial2.moving);
    }
    click(0);
    feed(0, 900);
    click(0);
    feed(0xff, 2600);
    assert(g_paused && !Serial2.moving);
    mock_gpio[PIN_BTN] = LOW;
    feed(0, 2140);
    assert(Serial2.moving && g_fsm.state()==Fsm::ST_START_CLEAR);
    mock_gpio[PIN_BTN] = HIGH;
    feed(0, 300);
    assert(g_motor.sentLeft()>=LINE_FOLLOW_MOTOR_START_PWM && g_motor.sentLeft()==g_motor.sentRight());
    assert(g_motor.sentLeft()==340 && g_motor.sentRight()==340);
    feed(0xbb, 100);
    feed(0xff, 100);
    assert(g_motor.sentLeft()==340 && g_motor.sentRight()==340);
    feed(0, 100);
    feed(0x18, 220);
    assert(g_fsm.state()==Fsm::ST_TRACK && g_motor.sentLeft()==340);
    execCmd("stop");
    puts("PASS: BOOT only, 2 s delay on white, stripe or narrow line, cancel, held button, restart and stripe crossing");
}

static void pass(int side) {
    launch();
    auto cmd = obstacle(side, 235);
    assert(cmd.left == 340 && cmd.right == 340);
    cmd = obstacle(side, 151);
    assert(cmd.left == 230 && cmd.right == 230 && g_fsm.state() == Fsm::ST_TRACK);
    cmd = obstacle(side, 150);
    assert(g_fsm.avoider().phase() == Avoider::PH_OUT && (cmd.left - cmd.right) * side < 0);
    assert(cmd.left * cmd.right < 0 && cmd.left + cmd.right > 0);
    const auto phase = [] { return g_fsm.avoider().phase(); };
    drive(44, 0x18);
    drive(6, side < 0 ? 0x03 : 0xc0);
    for (int n = 0; n < 130 && phase() == Avoider::PH_OUT; ++n) drive(1, 0);
    assert(phase() == Avoider::PH_DIAGONAL);
    for (int n = 0; n < 65 && phase() == Avoider::PH_DIAGONAL; ++n) drive(1, 0);
    assert(phase() == Avoider::PH_ALIGN);
    cmd = drive(1, 0);
    assert((cmd.left - cmd.right) * side > 0 && cmd.left * cmd.right < 0);
    for (int n = 0; n < 140 && phase() == Avoider::PH_ALIGN; ++n) drive(1, 0);
    assert(phase() == Avoider::PH_PASS);
    // Let the inside wheel cross zero after alignment, before checking the pass and search.
    drive(10, 0);
    assert(g_motor.sentLeft() > 0 && g_motor.sentRight() > 0);
}

static void longSearch(int side) {
    pass(side);
    int last = 0, switches = 0;
    bool seek = false, retry = false;
    for (int tick = 0; tick < 6500; ++tick) {
        const auto cmd = drive(1, 0);
        assert(!g_fsm.finished() && cmd.left > 0 && cmd.right > 0);
        assert(g_motor.sentLeft() > 0 && g_motor.sentRight() > 0);
        const int turn = (cmd.left > cmd.right) - (cmd.left < cmd.right);
        if (g_fsm.avoider().phase() == Avoider::PH_SEEK) {
            if (turn == side) seek = true;
            else if (turn == -side) retry = true;
        }
        if (turn && last && turn != last) ++switches;
        if (turn) last = turn;
    }
    assert(seek && retry && switches > 20 && g_fsm.state() == Fsm::ST_LOST);
    drive(1, 0x18);
    assert(g_fsm.state() == Fsm::ST_LOST);
    drive(2, 0);
    drive(2, 0x18);
    assert(g_fsm.state() == Fsm::ST_TRACK && Serial2.moving);
    drive(130, 0x18);
    assert(g_motor.sentLeft() == 340 && g_motor.sentRight() == 340);
    obstacle(-side, 145);
    assert(g_fsm.avoider().phase() == Avoider::PH_OUT);
    printf("PASS: side=%d continuous forward search, %d turn changes, recovered and rearmed\n", side, switches);
}

static void simultaneousEchoes(int side) {
    launch();
    // 03:57:35 run: right obstacle -> left turn -> both sonars at 111/108 mm.
    auto read = [side](int ticks, int mask, int other, int obstacle) {
        return drive(ticks, mask, side > 0 ? other : obstacle, side > 0 ? obstacle : other);
    };
    read(1, 0x18, 161, 108);
    read(18, 0x18, 161, 108);
    for (int i = 0; i < 24; ++i) {
        const auto turn = read(1, 0x18, i < 10 ? 111 : 95, 108);
        assert(g_fsm.avoider().side() == side && g_fsm.avoider().phase() == Avoider::PH_OUT);
        assert((turn.left - turn.right) * side < 0);
        assert(Serial2.moving && !strcmp(g_fsm.stateName(), "OUT"));
    }
    read(5, side < 0 ? 0x03 : 0xc0, 115, 121);
    for (int i = 0; i < 260 && g_fsm.avoider().phase() != Avoider::PH_PASS; ++i) {
        const auto cmd = read(1, 0, 115, 121);
        assert(cmd.left + cmd.right > 0 && g_fsm.avoider().side() == side);
    }
    assert(g_fsm.avoider().phase() == Avoider::PH_PASS);
    const auto passing = read(2, 0, 115, 121);
    assert(passing.left > 0 && passing.right > 0);
    drive(1, 0x18);
    assert(g_fsm.state() == Fsm::ST_TRACK);

    launch();
    const auto first = read(1, 0x18, 145, 101);
    assert(g_fsm.avoider().side() == side && (first.left - first.right) * side < 0);
    const auto close = read(12, 0x18, 110, 49);
    assert(close.left > 0 && close.left == close.right && close.left <= 200);
    assert(Serial2.moving && !strcmp(g_fsm.stateName(), "REJOIN"));
    read(120, 0x18, 117, 121);
    assert(!g_fsm.avoider().active() && g_motor.sentLeft() > 0 && g_motor.sentRight() > 0);
    drive(1, 0x18, 110, 111, false);
    assert(!Serial2.moving && !strcmp(g_fsm.stateName(), "SONAR_HOLD"));
    printf("PASS: side=%d locked detour, close-range line handoff, stale range still brakes\n", side);
}

// Make a tight bend *toward* the obstacle. The sonar must take control on
// the tick when the reading arrives, even before TRACK has confirmed LOST.
static void interruptBend(int side, int whiteTicks) {
    launch();
    const int edge = side > 0 ? 0x80 : 0x01;
    drive(28, edge);
    if (whiteTicks) drive(whiteTicks, 0);
    assert(g_fsm.state() == (whiteTicks > 12 ? Fsm::ST_LOST : Fsm::ST_TRACK));
    const auto cmd = drive(1, whiteTicks ? 0 : edge, side < 0 ? 108 : 161, side > 0 ? 108 : 161);
    assert(g_fsm.state() == Fsm::ST_AVOID && g_fsm.avoider().phase() == Avoider::PH_OUT);
    assert((cmd.left - cmd.right) * side < 0);
    // Old-direction drive must be gone by the next UART frame, respecting zero crossing.
    drive(1, whiteTicks ? 0 : edge, 111, 108);
    assert((g_motor.sentLeft() - g_motor.sentRight()) * side <= 0);
    drive(8, whiteTicks ? 0 : edge, 111, 108);
    assert((g_motor.sentLeft() - g_motor.sentRight()) * side < 0);
    drive(115, 0);
    assert(g_fsm.avoider().phase() == Avoider::PH_DIAGONAL);
    drive(200, 0);
    assert(g_fsm.avoider().phase() == Avoider::PH_PASS);
    drive(1, 0x18);
    assert(g_fsm.state() == Fsm::ST_TRACK);
}

// Through the actual main loop and the echo interrupt, without injecting
// a precomputed distance into the state machine.
static void echoDuringCorner() {
    const auto feed = [](int ticks, uint8_t mask) {
        mock_gray = mask;
        while (ticks--) {
            mock_us += CTRL_PERIOD_US;
            loop();
        }
    };
    execCmd("start");
    feed(450, 0x1f);
    feed(100, 0x18);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    feed(30, 0x80);
    feed(18, 0);
    for (int i = 0; i < 45 && !mock_interrupts[PIN_IR_R].handler; ++i) feed(1, 0);
    assert(mock_interrupts[PIN_IR_R].handler && g_fsm.state() == Fsm::ST_LOST);
    assert(g_motor.sentLeft() > 0 && g_motor.sentRight() < 0);
    const auto start = mock_us;
    mock_us += 350;
    mockInputEdge(PIN_IR_R, HIGH);
    mock_us += 631; // ~108 mm on the right
    mockInputEdge(PIN_IR_R, LOW);
    mock_us = start + CTRL_PERIOD_US;
    loop();
    assert(g_range.readMm(1) > 107 && g_range.readMm(1) < 109);
    assert(g_fsm.state() == Fsm::ST_AVOID && g_fsm.avoider().side() == 1);
    feed(1, 0);
    assert(g_motor.sentLeft() <= g_motor.sentRight());
    feed(8, 0);
    assert(g_motor.sentLeft() < 0 && g_motor.sentRight() > 0);
    execCmd("stop");
    puts("PASS: right echo interrupt -> next control tick interrupts a lost right bend -> left turn on UART");
}

// Two saved 04:16 runs. Inputs between logged events are held constant.
// After the last recorded sample (600 ms), supply a hypothetical clean exit.
static void slowDeparture(int side, bool second) {
    launch();
    auto sample = [side](int ticks, uint8_t mask, float l, float r) {
        if (side > 0) return drive(ticks, mask, l, r);
        uint8_t mirror = 0;
        for (int i = 0; i < 8; ++i) mirror |= ((mask >> i) & 1) << (7-i);
        return drive(ticks, mirror, r, l);
    };
    const auto early = sample(50, second ? 0x04 : 0x06, second ? 179 : 160, second ? 139 : 132);
    assert(early.left + early.right > 0 && early.left + early.right <= 60);
    assert(side * (early.left - early.right) <= -680);
    sample(50, second ? 0x08 : 0x0c, second ? 173 : 166, second ? 166 : 130);
    sample(20, second ? 0x20 : 0x30, 9999, second ? 129 : 163);
    const auto turn = sample(1, second ? 0x80 : 0x20, 1253, second ? 129 : 163);
    assert(g_fsm.avoider().phase() == Avoider::PH_OUT && Serial2.moving);
    assert(side * (turn.left-turn.right) < 0 && g_fsm.avoider().side() == side);
    sample(21, 0x80, 9999, 170);
    sample(3, 0, 9999, 220);
    assert(g_fsm.avoider().phase() == Avoider::PH_OUT);
    sample(1, 0, 9999, 270);
    assert(g_fsm.avoider().phase() == Avoider::PH_DIAGONAL);
    drive(25, 0);
    assert(g_fsm.avoider().phase() == Avoider::PH_DIAGONAL);
    drive(135, 0);
    assert(g_fsm.avoider().phase() == Avoider::PH_PASS);
    drive(1, 0xff);
    drive(8, 0x81);
    assert(g_fsm.state() == Fsm::ST_AVOID);
    drive(1, 0x08);
    assert(g_fsm.state() == Fsm::ST_TRACK && Serial2.moving);
}

static void departureLimit() {
    launch();
    drive(1, 0x04, 9999, 139);
    drive(122, 0x80, 9999, 129);
    assert(g_fsm.avoider().phase() == Avoider::PH_OUT);
    drive(60, 0x80, 9999, 129);
    assert(Serial2.moving && !strcmp(g_fsm.stateName(), "REJOIN"));
    launch();
    drive(1, 0x18, 9999, 139);
    drive(120, 0x01, 9999, 129);
    assert(Serial2.moving && !strcmp(g_fsm.stateName(), "REJOIN"));
}

static void catchDuringAlignment() {
    launch();
    drive(1, 0x04, 179, 139);
    drive(8, 0x80, 173, 166);
    drive(237, 0);
    assert(g_fsm.avoider().phase() == Avoider::PH_ALIGN);
    drive(9, 0x08, 210, 300);  // warning distance, no early handover
    assert(g_fsm.avoider().phase() == Avoider::PH_ALIGN);
    drive(3, 0x08);
    drive(1, 0x81);            // split marks reset the count
    drive(3, 0x08);
    assert(g_fsm.avoider().phase() == Avoider::PH_ALIGN);
    drive(1, 0x08);
    assert(g_fsm.avoider().phase() == Avoider::PH_ALIGN);
    // At 1310 ms, alignment still has 90 ms to run. The boundary sample counts.
    drive(17, 0x08);
    assert(g_fsm.avoider().phase() == Avoider::PH_ALIGN);
    drive(1, 0x08);
    assert(g_fsm.state() == Fsm::ST_TRACK && Serial2.moving);
    puts("PASS: alignment runs in full and its exit sample can hand back to PD");
}

static void instantPassCapture(int side) {
    for (int mask : {0x01, 0x80, 0x20, 0x0c, 0x06, 0x18, 0x38, 0x70}) {
        pass(side);
        drive(1, 0x81);
        drive(1, 0xff);
        drive(1, 0x3c);
        assert(g_fsm.avoider().phase() == Avoider::PH_PASS);
        // Inside the warning band, but neither sonar is at the detour threshold.
        const auto cmd = drive(1, mask, 185, 210);
        assert(!g_fsm.avoider().active() && g_fsm.state() == Fsm::ST_TRACK);
        assert(g_fsm.lastTrackPosition() == lineAt(mask).pos_mm);
        assert(cmd.left + cmd.right > 0);
        if (mask == 0x01) assert(cmd.left < cmd.right);
        if (mask == 0x80) assert(cmd.left > cmd.right);
    }
    pass(side);
    drive(289, 0);
    assert(g_fsm.avoider().phase() == Avoider::PH_PASS);
    drive(1, 0x0c);
    assert(g_fsm.state() == Fsm::ST_TRACK); // line beats seek at 1500 ms
    printf("PASS: side=%d immediate PASS -> PD on 1-3 adjacent sensors, edge and timeout included\n", side);
}

static void blockedDetour(int side) {
    auto read = [side](int ticks, int mask, float near, float far) {
        return drive(ticks, mask, side < 0 ? near : far, side < 0 ? far : near);
    };
    launch();
    obstacle(side, 145);
    // No shift. The same block stays in view even after the turn budget runs out.
    read(119, 0x18, 145, 9999);
    assert(g_fsm.state() == Fsm::ST_AVOID);
    for (int i = 0; i < 600; ++i) {
        const auto cmd = read(1, 0x18, i < 16 ? 130 : 52, 9999);
        assert(g_fsm.state() == Fsm::ST_TRACK && !g_fsm.avoider().active());
        assert(cmd.left == cmd.right && cmd.left > 0 && cmd.left <= 200);
        assert(Serial2.moving);
        if (i > 15) assert(g_motor.sentLeft() > 0 && g_motor.sentLeft() < 300 &&
                           g_motor.sentRight() == g_motor.sentLeft());
    }
    // One lost echo cannot start a second detour. A clear refresh window can.
    drive(45, 0x18);
    obstacle(side, 139);
    assert(!strcmp(g_fsm.stateName(), "REJOIN"));
    drive(65, 0x18);
    assert(!strcmp(g_fsm.stateName(), "TRACK"));
    obstacle(-side, 150);
    assert(g_fsm.state() == Fsm::ST_AVOID && g_fsm.avoider().side() == -side);
    execCmd("stop");
    assert(g_paused && !Serial2.moving);

    // If the planned path is blocked with no credible line, arc back toward
    // the last route. No reverse, no end-of-run, no lock on a split mark.
    launch();
    obstacle(side, 135);
    const auto seek = read(1, 0, 9999, 135);
    assert(g_fsm.state() == Fsm::ST_LOST && !strcmp(g_fsm.stateName(), "REJOIN_SEEK"));
    assert(seek.left > 0 && seek.right > 0 && (seek.left - seek.right)*side > 0);
    read(25, 0x81, 50, 60);
    read(1, 0x18, 50, 60);
    assert(g_fsm.state() == Fsm::ST_LOST);
    read(1, 0x18, 50, 60);
    assert(g_fsm.state() == Fsm::ST_TRACK && Serial2.moving);
    read(100, 0x81, 50, 60);
    assert(g_fsm.state() == Fsm::ST_LOST && Serial2.moving);
    read(5, side > 0 ? 0x80 : 1, 50, 60);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    for (int i = 0; i < 500; ++i) {
        const auto cmd = read(1, 0, 50, 60);
        assert(cmd.left >= 0 && cmd.right >= 0 && cmd.left + cmd.right > 0 && Serial2.moving);
    }
    read(100, 0x18, 50, 60);
    execCmd("stop");
    assert(g_paused && !Serial2.moving);
    // Renewed near echo just after an otherwise successful rejoin.
    pass(side);
    drive(1, 0x18);
    assert(g_fsm.state() == Fsm::ST_TRACK);
    read(130, 0x18, 135, 9999);
    assert(!strcmp(g_fsm.stateName(), "REJOIN") && Serial2.moving);
    printf("PASS: side=%d stalled turn, blocked path, split marks, repeat echo, rearm and stop\n", side);
}

static void exitEcho(int side) {
    // The obstacle can briefly get closer while the chassis pivots away.
    // Don't take back the turn if the intended lane is still clear.
    launch();
    obstacle(side, 125);
    for (int i = 0; i < 60; ++i) {
        const auto cmd = drive(1, i < 40 ? 0x18 : (side > 0 ? 0xc0 : 0x03),
                               side < 0 ? 72 : 9999, side > 0 ? 72 : 9999);
        assert(g_fsm.avoider().phase() == Avoider::PH_OUT);
        assert((cmd.left - cmd.right) * side < 0 && Serial2.moving);
    }
    // A fresh reading on the planned route must still end the manoeuvre.
    obstacle(-side, 75);
    assert(!strcmp(g_fsm.stateName(), "REJOIN"));
    printf("PASS: side=%d keep turning away from a close echo until the exit is blocked\n", side);
}

static void returnAfterBend(int side) {
    // Last bend carried the line away from the obstacle. It crossed the
    // centre just as we approached the prop. Use the shorter bend pass.
    const auto edge = side > 0 ? 0xc0 : 0x03;
    const auto away = side > 0 ? 0x06 : 0x60;
    auto begin = [=](int centered) {
        launch();
        drive(30, away);
        drive(centered, 0x18);
        drive(1, 0x18, side < 0 ? 135 : 9999, side > 0 ? 135 : 9999);
        assert(g_fsm.state() == Fsm::ST_AVOID);
        drive(20, 0x18);
        drive(20, edge);
    };
    begin(26);
    drive(39, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_OUT);
    drive(1, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_DIAGONAL);
    drive(55, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_DIAGONAL);
    drive(1, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_ALIGN);
    drive(144, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_PASS);
    drive(1, 0x06);
    assert(g_fsm.state()==Fsm::ST_TRACK);
    begin(26);
    drive(240, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_PASS);
    drive(119, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_PASS);
    auto cmd = drive(1, 0);
    assert(!strcmp(g_fsm.stateName(), "BEND_SEEK"));
    assert(cmd.left > 0 && cmd.right > 0 && (cmd.left - cmd.right) * side >= 300);
    drive(5, 0x18);
    assert(g_fsm.state()==Fsm::ST_TRACK);
    begin(220);
    drive(365, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_PASS);
    begin(26);
    auto passing = drive(350, 0, side < 0 ? 123 : 9999, side > 0 ? 123 : 9999);
    assert(g_fsm.avoider().phase()==Avoider::PH_PASS);
    assert(passing.left==passing.right && passing.left>0 && passing.left<=240);
    drive(59, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_PASS);
    drive(1, 0);
    assert(!strcmp(g_fsm.stateName(), "BEND_SEEK"));
    pass(side);
    drive(289, 0);  // 10 ticks in pass() plus 289 ticks = 1495 ms
    assert(g_fsm.avoider().phase() == Avoider::PH_PASS);
    drive(1, 0);
    assert(g_fsm.avoider().phase() == Avoider::PH_SEEK);
    printf("PASS: side=%d full timed stages on clear echo and delayed bend refresh\n", side);
}

static void lateFirstEcho(int side, bool lost) {
    launch();
    if (lost) drive(25, 0);
    const auto mask = lost ? 0 : (side > 0 ? 0x06 : 0x60);
    const auto step = [=](int ticks, int mm, bool ready=true) {
        return drive(ticks, mask, side > 0 ? 968 : mm, side > 0 ? mm : 968, ready);
    };
    // First measured close echo at 2912 ms (right 36 mm, left 968 mm, gray 06).
    step(1, 36, false);
    assert(!Serial2.moving && g_fsm.state()!=Fsm::ST_AVOID);
    const auto cmd = step(1, 36);
    assert(g_fsm.state()==Fsm::ST_AVOID && g_fsm.avoider().phase()==Avoider::PH_OUT);
    assert(g_fsm.avoider().side()==side && (cmd.right-cmd.left)*side==810);
    step(25, 22);
    assert((g_motor.sentRight()-g_motor.sentLeft())*side>0);
    drive(95, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_DIAGONAL);
    drive(56, 0);
    assert(g_fsm.avoider().phase()==Avoider::PH_ALIGN);
    printf("PASS: 36 mm first echo -> immediate OUT, mirror=%d lost=%d, full diagonal\n",side,lost);
}

static void protections() {
    launch();
    const auto close = drive(1, 0x18, 79, 145);
    assert(close.left > 0 && close.left == close.right && !strcmp(g_fsm.stateName(), "REJOIN"));
    launch();
    auto both = drive(4, 0x18, 150, 150);
    assert(g_fsm.state() == Fsm::ST_AVOID && both.left < both.right);
    launch();
    obstacle(-1, 145);
    drive(140, 0x18);
    assert(Serial2.moving && g_fsm.avoider().phase() == Avoider::PH_DIAGONAL); // clear echo cannot return to PD
    // A white start lacks the normal black-to-white departure cue. A short
    // clearing interrupted by a near reading must not count as a clear path.
    launch();
    drive(20, 0);
    drive(1, 0, 145, 111);
    assert(g_fsm.state() == Fsm::ST_AVOID && g_fsm.avoider().side() == 1);
    drive(55, 0);
    drive(15, 0, IR_NO_TARGET, 130);
    drive(51, 0);
    assert(Serial2.moving && !strcmp(g_fsm.stateName(), "REJOIN_SEEK"));
    // A single echo on the detour side hands off to the visible line.
    launch();
    obstacle(1, 145);
    obstacle(-1, 145);
    assert(Serial2.moving && !strcmp(g_fsm.stateName(), "REJOIN"));
    drive(1, 0x18, 111, 108);
    assert(!g_fsm.avoider().active() && !strcmp(g_fsm.stateName(), "REJOIN"));
    pass(1);
    drive(1, 0x18);
    assert(g_fsm.state() == Fsm::ST_TRACK && Serial2.moving);
    pass(-1);
    drive(1300, 0);
    assert(g_fsm.state() == Fsm::ST_LOST && Serial2.moving);
    drive(5, 0, 144, 79);
    assert(Serial2.moving && !strcmp(g_fsm.stateName(), "REJOIN_SEEK"));
    drive(1, 0, IR_NO_TARGET, IR_NO_TARGET, false);
    assert(!Serial2.moving);
    drive(110, 0);
    assert(g_fsm.state() == Fsm::ST_LOST && Serial2.moving);
    launch();
    drive(3300, 0x18);
    drive(10, 0x18, 48, 140);
    drive(3, 0xff, 48, 140);
    assert(!Serial2.moving && !strcmp(g_fsm.stateName(), "FINISH"));
    launch();
    drive(12, 0x18, 45, 111);
    assert(Serial2.moving);
    mock_gpio[PIN_BTN] = LOW;
    for (int i = 0; i < 10; ++i) { mock_us += CTRL_PERIOD_US; loop(); }
    mock_gpio[PIN_BTN] = HIGH;
    assert(g_paused && !Serial2.moving);
    puts("PASS: close obstacle, stale range, no-shift, search resume, true finish and BOOT");
}

static void keepLastEncounter() {
    // The last run on the real board was overwritten by a start timeout.
    // Save a run with an obstacle and a later run with no obstacle, then
    // recreate the logger to ensure retrieval comes from mock NVS only.
    auto sample = [](int mask, float l, float r) {
        const auto before = g_fsm.state();
        drive(1, mask, l, r);
        g_avoid_log.sample(g_fsm, g_motor, mask, l, r);
        if (before != Fsm::ST_AVOID && g_fsm.state() == Fsm::ST_AVOID) g_avoid_log.triggered();
    };
    for (int distance : {140, 55}) {
        launch();
        const unsigned before = mockBlobWrites();
        for (int tick = 0; tick < 205; ++tick) sample(0x18, distance, distance == 55 ? 142 : 9999);
        assert(Serial2.moving && mockBlobWrites() == before);
        execCmd("stop");
        assert(!Serial2.moving);
        launch();
        sample(0x18, 9999, 9999);
        execCmd("stop");
        g_avoid_log = AvoidLog{};
        Serial.frames.clear();
        execCmd("avoidlog");
        assert(!Serial.frames.empty() && Serial.frames.back().find("TRACK") != std::string::npos);
        Serial.frames.clear();
        execCmd("nearlog");
        assert(!Serial.frames.empty() && Serial.frames.back().find("REJOIN") != std::string::npos);
        const char* expected = distance == 140 ? "triggers=1 minL=140" : "triggers=0 minL=55";
        assert(Serial.frames.front().find(expected) != std::string::npos);
    }
    puts("PASS: nearlog retains last obstacle run across a later empty course, writes only after braking");
}

int main() {
    settings();
    bootStart();
    for (int side : {-1, 1}) for (bool second : {false, true}) slowDeparture(side, second);
    departureLimit();
    catchDuringAlignment();
    for (int side : {-1,1}) instantPassCapture(side);
    puts("PASS: late lateral shift on both 04:16 traces, full gap, prompt recapture, bounded fallback");
    echoDuringCorner();
    for (int side : {-1, 1}) for (int n : {4, 0, 13, 55, 250}) interruptBend(side, n);
    puts("PASS: immediate sonar takeover in curves, white gaps, sharp turns and long searches");
    for (int side : {-1, 1}) simultaneousEchoes(side);
    for (int side : {-1, 1}) longSearch(side);
    for (int side : {-1, 1}) blockedDetour(side);
    for (int side : {-1, 1}) exitEcho(side);
    for (int side : {-1, 1}) returnAfterBend(side);
    for (int side : {-1,1}) for (bool lost : {false,true}) lateFirstEcho(side,lost);
    protections();
    keepLastEncounter();
}
