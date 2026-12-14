#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include "algo/line_pos.h"
#include "app/fsm.h"
#include "bsp/gray8.h"
#include "bsp/motor.h"
#if __has_include("app/run_log.h")
#include "app/run_log.h"
#define TRIAL_RUN_LOG 1
#endif

static_assert(LINE_FOLLOW_ONLY, "The driving trial must use pure line following");

namespace {
constexpr double pi = 3.141592653589793;
constexpr double dt = CTRL_PERIOD_US / 1e6;
constexpr double halfLineWidth = 10.0;
constexpr double halfStripeLength = 250.0;
constexpr double sensorLead = 82.0;       // mm from the model's turning center
constexpr double effectiveTrack = 130.0;  // mm, includes the effect of four-wheel scrub
constexpr double motorDeadband = 0.18;    // fraction of full command, assumed
constexpr double motorTau = 0.085;        // seconds, assumed first-order response
constexpr double fullSpeed = ESTIMATED_MAX_MMPS * (7.4 / BATTERY_FULL_V) * 0.82;

struct Point {
    double x;
    double y;

    Point operator+(Point p) const { return {x + p.x, y + p.y}; }
    Point operator-(Point p) const { return {x - p.x, y - p.y}; }
    Point operator*(double k) const { return {x * k, y * k}; }
};

double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
double length(Point p) { return std::hypot(p.x, p.y); }
Point forward(double heading) { return {std::cos(heading), std::sin(heading)}; }
Point right(Point direction) { return {-direction.y, direction.x}; }
Point unit(Point p) { return p * (1.0 / length(p)); }

struct Hit {
    size_t edge;
    double error2;
    double progress;
};

struct Path {
    std::vector<Point> points;
    std::vector<double> progress;
    Point startNormal;
    Point finishNormal;

    void add(Point p) {
        progress.push_back(points.empty() ? 0.0 : progress.back() + length(p - points.back()));
        points.push_back(p);
    }

    Hit nearest(Point p, size_t near, size_t span) const {
        Hit best{near, 1e100, 0.0};
        const size_t first = near > span ? near - span : 0;
        const size_t end = std::min(points.size() - 1, near + span + 1);
        for (size_t i = first; i < end; ++i) {
            const Point segment = points[i + 1] - points[i];
            const Point offset = p - points[i];
            const double t = std::clamp(dot(offset, segment) / dot(segment, segment), 0.0, 1.0);
            const Point residual = offset - segment * t;
            const double error2 = dot(residual, residual);
            if (error2 < best.error2) {
                best = {i, error2, progress[i] + t * (progress[i + 1] - progress[i])};
            }
        }
        return best;
    }
};

void straight(Path& path, double heading, double distance) {
    const Point origin = path.points.back();
    const Point direction = forward(heading);
    const int count = static_cast<int>(std::ceil(distance / 5.0));
    for (int i = 1; i <= count; ++i) path.add(origin + direction * (distance * i / count));
}

void arc(Path& path, double& heading, double angle, double radius) {
    const double signedRadius = std::copysign(radius, angle);
    const Point center = path.points.back() + right(forward(heading)) * signedRadius;
    const int count = static_cast<int>(std::ceil(radius * std::abs(angle) / 5.0));
    for (int i = 1; i <= count; ++i) {
        const double nextHeading = heading + angle * i / count;
        path.add(center - right(forward(nextHeading)) * signedRadius);
    }
    heading += angle;
}

Path mapCourse() {
    // Hand-traced centerline from Figure 1 in the local rules PDF, page 3.
    // These are figure pixel coordinates, westbound from Xi'an to Rome.
    const Point trace[] = {
        {682,504},{669,498},{660,490},{655,478},{651,468},{644,460},
        {635,455},{621,453},{613,449},{609,442},{609,432},{605,424},
        {597,421},{588,424},{579,432},{573,435},{564,435},{556,436},
        {547,441},{537,452},{529,457},{520,454},{510,446},{501,440},
        {493,439},{484,444},{476,452},{468,464},{460,477},{452,485},
        {442,489},{431,490},{420,490},{408,492},{400,498},{392,506},
        {382,512},{372,514},{361,510},{349,500},{341,489},{335,472},
        {330,459},{323,451},{313,445},{303,439},{293,428},{281,416},
        {266,405},{252,396},{239,391},{227,389},{220,392},{215,398},
        {213,406},{213,418},{216,431},{221,439},{229,445}
    };
    constexpr size_t count = sizeof(trace) / sizeof(trace[0]);
    Point points[count];
    for (size_t i = 0; i < count; ++i) {
        points[i] = {(trace[i].x - 189.0) * (6200.0 / 537.0),
                     (trace[i].y - 370.0) * (2000.0 / 175.0)};
    }
    Path path;
    path.add(points[0]);
    for (size_t i = 0; i + 1 < count; ++i) {
        const Point p0 = points[i == 0 ? 0 : i - 1];
        const Point p1 = points[i];
        const Point p2 = points[i + 1];
        const Point p3 = points[std::min(i + 2, count - 1)];
        const int divisions = static_cast<int>(std::ceil(length(p2 - p1) / 4.0));
        for (int j = 1; j <= divisions; ++j) {
            const double t = static_cast<double>(j) / divisions;
            path.add((p1 * 2.0 + (p2 - p0) * t +
                (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * (t * t) +
                (p1 * 3.0 - p0 - p2 * 3.0 + p3) * (t * t * t)) * 0.5);
        }
    }
    path.startNormal = unit({-39, -17});
    path.finishNormal = unit({-36, -24});
    return path;
}

Path makeCourse(const std::string& name) {
    if (name == "map") return mapCourse();
    Path path;
    double heading = 0.0;
    path.add({0.0, 0.0});
    path.startNormal = forward(heading);
    straight(path, heading, 480.0);
    if (name == "s") {
        arc(path, heading, pi / 2, 160.0);
        straight(path, heading, 100.0);
        arc(path, heading, -pi / 2, 160.0);
    } else if (name == "shallowl" || name == "shallowr") {
        const double direction = name == "shallowr" ? 1.0 : -1.0;
        arc(path, heading, direction * pi / 6, 320.0);
    } else if (name == "shallow-s" || name == "shadow-s") {
        arc(path, heading, pi / 8, 240.0);
        straight(path, heading, 70.0);
        arc(path, heading, -pi / 4, 240.0);
        straight(path, heading, 70.0);
        arc(path, heading, pi / 8, 240.0);
    } else if (name == "sr80" || name == "sl80") {
        const double direction = name == "sr80" ? 1.0 : -1.0;
        arc(path, heading, direction * pi / 2, 80.0);
        straight(path, heading, 55.0);
        arc(path, heading, -direction * pi / 2, 80.0);
    } else if (name == "sr65" || name == "sl65" || name == "sl130" || name == "sr130") {
        const double direction = name[1] == 'r' ? 1.0 : -1.0;
        arc(path, heading, direction * pi / 2, 100.0);
        const double degrees = (name == "sl130" || name == "sr130") ? 130.0 : 90.0;
        arc(path, heading, -direction * degrees * pi / 180.0, 65.0);
    } else if (name != "straight") {
        const double direction = name[0] == 'r' ? 1.0 : -1.0;
        arc(path, heading, direction * pi / 2, std::stod(name.substr(1)));
    }
    // Keep the original bend/launch/gap inputs and provide a physical run-out long
    // enough to reach the speed-scaled exam finish gate even at v=0.70.
    straight(path, heading, std::max(560.0, 6600.0 - path.progress.back()));
    path.finishNormal = forward(heading);
    return path;
}

bool onStripe(Point p, Point center, Point normal) {
    const Point relative = p - center;
    return std::abs(dot(relative, normal)) <= halfLineWidth &&
           std::abs(dot(relative, right(normal))) <= halfStripeLength;
}

uint8_t sensors(const Path& path, size_t localEdge, Point center, Point direction) {
    const Point bar = center + direction * sensorLead;
    uint8_t mask = 0;
    for (int ch = 0; ch < GRAY_N; ++ch) {
        const Point p = bar + right(direction) * ((ch - (GRAY_N - 1) / 2.0) * GRAY_PITCH_MM);
        if (path.nearest(p, localEdge, 60).error2 <= halfLineWidth * halfLineWidth ||
            onStripe(p, path.points.front(), path.startNormal) ||
            onStripe(p, path.points.back(), path.finishNormal)) {
            mask |= 1u << ch;
        }
    }
    return mask;
}

uint8_t shadowMask(uint8_t mask, double progress, int step) {
    if (progress >= 420.0 && progress < 485.0) {
        const uint8_t wide = mask | (mask << 1) | (mask >> 1);
        const uint8_t groups = wide & ~(wide << 1);
        if (__builtin_popcount(wide) == 4 && __builtin_popcount(groups) == 1) return wide;
    }
    if ((progress < 545.0 || progress >= 615.0) && (progress < 870.0 || progress >= 935.0)) return mask;
    const int phase = step % 17;
    if (phase < 2) return 0;  // 两帧全白，模拟数字门限短暂翻转。
    if (phase < 12) return mask | ((mask & 0x0f) ? 0x80 : 0x01);
    return mask;
}

double steadySpeed(double pwm, double gain) {
    const double magnitude = std::max(0.0, std::abs(pwm) - motorDeadband);
    return std::copysign(fullSpeed * gain * magnitude / (1.0 - motorDeadband), pwm);
}

struct Drive {
    double left = 0;
    double right = 0;
    double vl = 0;
    double vr = 0;

    void acceptSerialFrame() {
        if (Serial2.frames.empty()) return;
        double a, b, c, d;
        if (std::sscanf(Serial2.frames.back().c_str(), "$Car_Pwm:%lf,%lf,%lf,%lf!", &a, &b, &c, &d) != 4) {
            throw std::runtime_error("Invalid motor command frame");
        }
        left = (a * MOTOR_DIR_A + c * MOTOR_DIR_C) / 2.0;
        right = (b * MOTOR_DIR_B + d * MOTOR_DIR_D) / 2.0;
        Serial2.frames.clear();
    }

    void step(double rightGain) {
        const double response = 1.0 - std::exp(-dt / motorTau);
        vl += response * (steadySpeed(left, 1.0) - vl);
        vr += response * (steadySpeed(right, rightGain) - vr);
    }
};

void printSteadyPwm(float kp, float kd) {
    std::puts("error_mm,outside_pwm,inside_pwm,diff_pwm,mean_pwm");
    for (const int error_mm : {5, 10, 15, 18, 20, 25, 30, 35}) {
        mock_us = 0;
        Tracker tracker;
        tracker.setGains(kp, kd);
        tracker.setBaseSpeed(V_BASE_DEFAULT);
        Motor motor;
        motor.begin();
        Drive drive;
        for (int i = 0; i < 200; ++i) {
            mock_us += CTRL_PERIOD_US;
            const auto cmd = tracker.step(error_mm, 0.0f, 1.0f, dt, true);
#if defined(LINE_FOLLOW_MOTOR_START_PWM)
            motor.set(cmd.left, cmd.right, true);
#else
            motor.set(cmd.left, cmd.right);
#endif
            drive.acceptSerialFrame();
        }
        const int outside = std::lround(drive.left * 1000.0);
        const int inside = std::lround(drive.right * 1000.0);
        std::printf("%d,%d,%d,%d,%.1f\n", error_mm, outside, inside,
                    std::abs(outside - inside), (outside + inside) * 0.5);
    }
}

// Decode the UART frames, including both possible phases of the 10 ms transmitter.
void printReturnPwm() {
    enum class Trial { Motor, Controller, Ramp };
    for (int phase : {0, 1}) {
        for (auto test : {Trial::Motor, Trial::Controller, Trial::Ramp}) {
            mock_us = 0;
            Tracker tracker;
            tracker.setGains(KP_DEFAULT, KD_DEFAULT);
            tracker.setBaseSpeed(V_BASE_DEFAULT);
            Motor motor;
            motor.begin();
            Drive drive;
            drive.acceptSerialFrame();
            const auto tick = [&](float error, bool straight = false) {
                mock_us += CTRL_PERIOD_US;
                const auto cmd = straight ? tracker.straight(V_BASE_DEFAULT)
                                          : tracker.step(error, 0, 1, dt, true);
#if defined(LINE_FOLLOW_MOTOR_START_PWM)
                motor.set(cmd.left, cmd.right, true);
#else
                motor.set(cmd.left, cmd.right);
#endif
                const bool sent = !Serial2.frames.empty();
                drive.acceptSerialFrame();
                return sent;
            };
            for (int i = 0; i < 200 + phase; ++i) tick(test == Trial::Ramp ? 35 : 15);
            if (test == Trial::Ramp) {
                // A continuous -200 mm/s input. Report only freshly transmitted frames.
                for (int e = 34; e >= 0; --e) {
                    if (tick(e) && (e == 10 || e == 5 || e == 0)) {
                        const int l = std::lround(drive.left * 1000), r = std::lround(drive.right * 1000);
                        std::printf("ramp e=%d left=%d right=%d L-R=%d\n", e, l, r, l-r);
                    }
                }
                continue;
            }
            int settled = -1;
            for (int i = 0; i < 100; ++i) {
                tick(0, test == Trial::Motor);
                if (std::lround(drive.left * 1000) != 340 || std::lround(drive.right * 1000) != 340)
                    settled = -1;
                else if (settled < 0)
                    settled = i * CTRL_PERIOD_US / 1000; // first changed input at t=0
            }
            std::printf("%s phase=%d settle_ms=%d\n", test == Trial::Motor ? "motor" : "PD+motor", phase, settled);
        }
    }
}

void run(const Path& path, double cruise, double rightGain, float kp, float kd, bool shadow,
         double offsetMm = 0.0, double yawDeg = 0.0, bool disturb = false, int gapMs = 0,
         int gapPosition = 0) {
    // Offset the sensor bar along the stripe, then rotate the car about the bar center.
    double heading = std::atan2(path.startNormal.y, path.startNormal.x) + (disturb ? 0.0 : yawDeg * pi / 180.0);
    Point position = path.points.front() + right(path.startNormal) * (disturb ? 0.0 : offsetMm)
                     - forward(heading) * sensorLead;
    Gray8 gray;
    gray.begin();
    Fsm fsm;
    fsm.begin();
    if (cruise >= 0.0) fsm.tracker().setBaseSpeed(cruise);
    fsm.tracker().setGains(kp, kd);
    Motor motor;
    motor.begin();
    Drive drive;
    size_t localEdge = 0;
    double bestProgress = 0.0;
    double trackError2 = 0.0;
    double peakError = 0.0;
    double lostSeconds = 0.0;
    double trackTime = 0.0;
    double finishSeconds = -1.0;
    int lostEpisodes = 0;
    int gapStart = -1;
    Fsm::State previousState = Fsm::ST_ARM;
#if TRIAL_RUN_LOG
    RunLog log;
#endif
    const double timeout = std::max(35.0, path.progress.back() / 160.0 + 12.0);

    std::puts("path,x,y");
    for (const Point p : path.points) std::printf("p,%.2f,%.2f\n", p.x, p.y);
    std::printf("stripe,%.5f,%.5f,%.5f,%.5f\n",
                path.startNormal.x, path.startNormal.y, path.finishNormal.x, path.finishNormal.y);
    std::puts("sample,t,x,y,heading,mask,pos,state,targetL,targetR,pwmL,pwmR,speedL,speedR");
    for (int step = 0; step * dt <= timeout; ++step) {
        mock_us = static_cast<uint64_t>(step) * CTRL_PERIOD_US;
        if (disturb && step == 4000000 / CTRL_PERIOD_US) {
            if (fsm.state() != Fsm::ST_TRACK) throw std::runtime_error("Not tracking at disturbance");
            position.y += offsetMm;
            heading += yawDeg * pi / 180.0;
        }
        const Point direction = forward(heading);
        const Point bar = position + direction * sensorLead;
        const Hit sensorHit = path.nearest(bar, localEdge, 28);
        localEdge = sensorHit.edge;
        bestProgress = std::max(bestProgress, sensorHit.progress);
        mock_gray = sensors(path, localEdge, position, direction);
        // Inject a single dropout near the apex of the first 90-degree R55 turn.
        // After the gap, all inputs again come from the moving car and the physical path.
        const bool atGap = gapPosition == 0 ? sensorHit.progress >= 520.0 :
            sensorHit.progress > 450.0 && fsm.state() == Fsm::ST_TRACK &&
            std::abs(fsm.lastTrackPosition()) == gapPosition;
        if (gapMs > 0 && atGap && gapStart < 0) {
            gapStart = step;
            std::printf("gap,%.3f\n", step * dt);
        }
        if (gapStart >= 0 && (step - gapStart) * CTRL_PERIOD_US < gapMs * 1000) mock_gray = 0;
        if (shadow) mock_gray = shadowMask(mock_gray, sensorHit.progress, step);
        gray.scan();
        const auto line = lineAnalyze(gray.norm(), GRAY_PITCH_MM, GRAY_REVERSED);
        // Deliberately present close obstacles. Pure line mode must ignore them.
        const auto cmd = fsm.update(line, IR_DETECT_MM, IR_DETECT_MM, dt);
#if defined(LINE_FOLLOW_MOTOR_START_PWM)
        const auto state = fsm.state();
        motor.set(cmd.left, cmd.right, state == Fsm::ST_TRACK || state == Fsm::ST_LOST);
#else
        motor.set(cmd.left, cmd.right);
#endif
#if TRIAL_RUN_LOG
        // Firmware stops sampling once parked. Older comparison snapshots may predate RunLog.
        if (previousState != Fsm::ST_FINISH && previousState != Fsm::ST_START_TIMEOUT)
            log.sample(previousState, fsm, line, motor, fsm.tracker().baseSpeed());
#endif
        drive.acceptSerialFrame();
        if (fsm.state() == Fsm::ST_AVOID) throw std::runtime_error("Avoidance was enabled");
        if (fsm.state() == Fsm::ST_LOST) {
            lostSeconds += dt;
            if (previousState != Fsm::ST_LOST) ++lostEpisodes;
        }
        if (fsm.state() == Fsm::ST_TRACK || fsm.state() == Fsm::ST_LOST) {
            trackTime += dt;
            trackError2 += sensorHit.error2 * dt;
            peakError = std::max(peakError, std::sqrt(sensorHit.error2));
        }
        if (fsm.finished() && finishSeconds < 0.0) finishSeconds = step * dt;
        if (gapMs > 0 || step % (MOTOR_FRAME_MS * 1000 / CTRL_PERIOD_US) == 0) {
            std::printf("s,%.3f,%.2f,%.2f,%.5f,%u,%.1f,%d,%d,%d,%.0f,%.0f,%.1f,%.1f\n",
                        step * dt, position.x, position.y, heading, mock_gray,
                        line.pos_mm, fsm.state(), cmd.left, cmd.right, drive.left * 1000,
                        drive.right * 1000, drive.vl, drive.vr);
        }
        previousState = fsm.state();
        if (finishSeconds >= 0.0 && step * dt - finishSeconds >= 0.45) break;

        drive.step(rightGain);
        const double delta = (drive.vl - drive.vr) / effectiveTrack * dt;
        const double distance = (drive.vl + drive.vr) / 2.0 * dt;
        position = position + forward(heading + delta / 2.0) * distance;
        heading = std::remainder(heading + delta, 2.0 * pi);
    }

    const double endDistance = length(position + forward(heading) * sensorLead - path.points.back());
    const bool reachedEnd = fsm.state() == Fsm::ST_FINISH && bestProgress >= 0.97 * path.progress.back()
        && endDistance <= 65.0 && trackTime > 0.0;
    std::printf("result,%s,%d,%.2f,%.3f,%.1f,%.1f,%d,%.3f,%.1f,%.1f,%.2f\n",
                fsm.stateName(), reachedEnd, bestProgress / path.progress.back() * 100.0,
                finishSeconds, trackTime > 0.0 ? std::sqrt(trackError2 / trackTime) : 0.0,
                peakError, lostEpisodes, lostSeconds, endDistance, path.progress.back(),
                fsm.tracker().baseSpeed());
}
}

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--return-pwm") {
        printReturnPwm();
        return 0;
    }
    if ((argc == 5 || argc == 6) && std::string(argv[1]) == "--gap") {
        run(makeCourse(argv[2]), -1, std::stod(argv[3]), KP_DEFAULT, KD_DEFAULT, false,
            0.0, 0.0, false, std::stoi(argv[4]), argc == 6 ? std::stoi(argv[5]) : 0);
        return 0;
    }
    if (argc == 5 && (std::string(argv[1]) == "--launch" || std::string(argv[1]) == "--disturb")) {
        const bool disturb = std::string(argv[1]) == "--disturb";
        Path path = makeCourse("straight");
        run(path, -1, std::stod(argv[2]), KP_DEFAULT, KD_DEFAULT, false,
            std::stod(argv[3]), std::stod(argv[4]), disturb);
        return 0;
    }
    const bool steady = argc >= 2 && std::string(argv[1]) == "--steady";
    if (steady ? (argc != 2 && argc != 4) : (argc != 4 && argc != 6)) {
        std::fprintf(stderr, "usage: line_trial course cruise right-wheel-speed-gain [kp kd]\n"
                             "       line_trial --steady [kp kd]\n"
                             "       line_trial --return-pwm\n"
                             "       line_trial --gap l55|r55 right-gain gap-ms [abs-last-pos-mm]\n"
                             "       line_trial --launch|--disturb right-gain offset-mm yaw-deg\n");
        return 2;
    }
    try {
        if (steady) {
            printSteadyPwm(argc == 4 ? std::stof(argv[2]) : KP_DEFAULT,
                           argc == 4 ? std::stof(argv[3]) : KD_DEFAULT);
            return 0;
        }
        const float kp = argc == 6 ? std::stof(argv[4]) : KP_DEFAULT;
        const float kd = argc == 6 ? std::stof(argv[5]) : KD_DEFAULT;
        const std::string course = argv[1];
        run(makeCourse(course), std::stod(argv[2]), std::stod(argv[3]), kp, kd, course == "shadow-s");
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
