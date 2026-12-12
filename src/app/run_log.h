#pragma once
#include <Preferences.h>
#include "app/fsm.h"
#include "bsp/motor.h"

// 脱机跑车时只累计 RAM 统计。自动停车发出零指令后才写一次 NVS。
class RunLog {
    struct Summary {
        uint32_t elapsed_ms = 0, clear_ms = 0, lost_ms = 0, limited_ms = 0;
        uint32_t lost_cnt = 0, max_lost_ms = 0, max_lost_at_ms = 0;
        uint32_t cruise_ms = 0, max_gap_ms = 0, frames = 0;
        uint32_t near_samples = 0;
        int32_t near_sum = 0;
        int base_pwm = 0;
        bool timeout = false;
    };
    Summary run_;
    uint32_t last_ms_ = 0, first_frame_ = 0, lost_start_ms_ = 0;

    // A 版保留 runs1，B 版独立存两圈，往返烧录不会把另一版的记录当成本版。
    static void read(Preferences& prefs, Summary (&history)[2]) {
        if (prefs.getBytesLength("runs2") == sizeof(history))
            prefs.getBytes("runs2", history, sizeof(history));
    }

    void save() const {
        Preferences prefs;
        Summary history[2]{};
        bool saved = false;
        if (prefs.begin("line-log", false)) {
            read(prefs, history);
            history[1] = history[0];
            history[0] = run_;
            saved = prefs.putBytes("runs2", history, sizeof(history)) == sizeof(history);
            prefs.end();
        }
        if (!saved) Serial.println("# run log save failed");
    }

public:
    void sample(Fsm::State before, const Fsm& fsm, const LineInfo& line, const Motor& motor, float base) {
        const uint32_t now = millis();
        if (before == Fsm::ST_ARM) {
            if (fsm.state() == Fsm::ST_START_CLEAR) {
                run_ = {};
                last_ms_ = now;
                first_frame_ = motor.frames();
            }
            return;
        }
        const uint32_t ms = now - last_ms_;
        last_ms_ = now;
        run_.elapsed_ms += ms;
        if (ms > run_.max_gap_ms) run_.max_gap_ms = ms;
        if (before == Fsm::ST_START_CLEAR) run_.clear_ms += ms;
        // 只在进出 LOST 时统计，包含搜索超时停车。用实际经过时间，避免 dt 截断。
        if (before != fsm.state()) {
            if (fsm.state() == Fsm::ST_LOST) {
                ++run_.lost_cnt;
                lost_start_ms_ = run_.elapsed_ms;
            } else if (before == Fsm::ST_LOST) {
                const uint32_t duration = run_.elapsed_ms - lost_start_ms_;
                run_.lost_ms += duration;
                if (duration > run_.max_lost_ms) {
                    run_.max_lost_ms = duration;
                    run_.max_lost_at_ms = lost_start_ms_;
                }
            }
        }
        if (fsm.finished()) {
            run_.timeout = fsm.state() == Fsm::ST_START_TIMEOUT;
            run_.frames = motor.frames() - first_frame_;
            run_.base_pwm = lroundf(base * MOTOR_MAX_PWM);
            save();
        } else if (fsm.state() == Fsm::ST_TRACK) {
            if (fsm.trackLimited()) run_.limited_ms += ms;
            const int l = motor.lastLeft(), r = motor.lastRight();
            if (l >= 320 && r >= 320) run_.cruise_ms += ms;
            if (line.narrow && fabsf(line.pos_mm) <= 5.0f) {
                run_.near_sum += l + r;
                ++run_.near_samples;
            }
        }
    }

    static void print() {
        Preferences prefs;
        Summary history[2]{};
        if (prefs.begin("line-log", true)) {
            read(prefs, history);
            prefs.end();
        }
        if (!history[0].elapsed_ms) Serial.println("# no saved line runs");
        for (int i = 0; i < 2; ++i) {
            const Summary& s = history[i];
            if (!s.elapsed_ms) continue;
            Serial.printf("# run%d %s ms=%u clear_ms=%u lost_ms=%u limited_ms=%u cruise_ms=%u "
                          "base_pwm=%d near_pwm=%.1f near_n=%u max_gap_ms=%u frames=%u "
                          "lost_cnt=%u max_lost_ms=%u max_lost_at_ms=%u\n",
                          i + 1, s.timeout ? "START_TIMEOUT" : "FINISH", s.elapsed_ms, s.clear_ms,
                          s.lost_ms, s.limited_ms, s.cruise_ms, s.base_pwm,
                          s.near_samples ? s.near_sum / (2.0f * s.near_samples) : 0.0f,
                          s.near_samples, s.max_gap_ms, s.frames,
                          s.lost_cnt, s.max_lost_ms, s.max_lost_at_ms);
        }
    }
};
