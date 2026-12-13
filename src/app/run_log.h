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
    // Summary 保持 C 版 runs2 布局。runs3 把两圈汇总和最新圈事件放在同一个 NVS 值里。
    static constexpr unsigned CAPACITY = 48;
    static constexpr int16_t NO_RECOVERY = INT16_MIN;
    struct __attribute__((packed)) Event {
        uint32_t t_ms, dur_ms;
        int16_t last_pos_x10, rec_pos_x10, pre_l, pre_r;
        int8_t dir; // 初始搜索方向，右 +1，左 -1
    };
    enum Bucket : uint8_t { CENTER, FIVE, TEN, FIFTEEN, EDGE, UNKNOWN, BUCKETS };
    struct Stats {
        uint32_t track_ms = 0, pos_ms[BUCKETS] = {};
        uint32_t flips = 0, near_flips = 0, zero_five = 0;
        bool available = false;
    };
    struct History {
        Summary runs[2];
        Stats stats[2];
        Event events[CAPACITY];
    };
    Summary run_;
    Stats stats_;
    Event events_[CAPACITY]{};
    Bucket previous_bin_ = UNKNOWN;
    int16_t pre_l_ = 0, pre_r_ = 0;
    int8_t last_sign_ = 0, near_sign_ = 0;
    uint32_t last_ms_ = 0, first_frame_ = 0, lost_start_ms_ = 0;

    static void read(Preferences& prefs, History& h) {
        if (prefs.getBytesLength("runs3") == sizeof(h) &&
            prefs.getBytes("runs3", &h, sizeof(h)) == sizeof(h)) return;
        // 首次换固件仍能查看旧的两圈，且不覆盖 C 版的存档。
        if (prefs.getBytesLength("runs2") == sizeof(h.runs))
            prefs.getBytes("runs2", h.runs, sizeof(h.runs));
    }

    void save() const {
        Preferences prefs;
        History h{};
        bool saved = false;
        if (prefs.begin("line-log", false)) {
            read(prefs, h);
            h.runs[1] = h.runs[0];
            h.stats[1] = h.stats[0];
            h.runs[0] = run_;
            h.stats[0] = stats_;
            for (unsigned i = 0; i < CAPACITY; ++i)
                h.events[i] = i < run_.lost_cnt ? events_[i] : Event{};
            saved = prefs.putBytes("runs3", &h, sizeof(h)) == sizeof(h);
            prefs.end();
        }
        if (!saved) Serial.println("# run log save failed");
    }

    static Bucket positionBin(const LineInfo& line) {
        // 全白确认期、宽黑和分离黑区不计为 0 mm。数字窄线的质心按 5 mm 分档。
        if (!line.narrow) return UNKNOWN;
        const float p = fabsf(line.pos_mm);
        if (p < 2.5f) return CENTER;
        if (p < 7.5f) return FIVE;
        if (p < 12.5f) return TEN;
        return p < 20.0f ? FIFTEEN : EDGE;
    }

    static void countFlip(int8_t sign, int8_t& previous, uint32_t& count) {
        if (!sign) return; // + / 0 / - 算一次，+ / 0 / + 不算
        if (previous && sign != previous) ++count;
        previous = sign;
    }

    void trackSample(Fsm::State before, const LineInfo& line, const Motor& motor) {
        if (before != Fsm::ST_TRACK) {
            last_sign_ = near_sign_ = 0;
            previous_bin_ = UNKNOWN;
        }
        const Bucket bin = positionBin(line);
        pre_l_ = motor.sentLeft();
        pre_r_ = motor.sentRight();
        const int8_t sign = (pre_l_ > pre_r_) - (pre_l_ < pre_r_);
        countFlip(sign, last_sign_, stats_.flips);
        if (bin <= FIVE) {
            if (previous_bin_ <= FIVE && previous_bin_ != bin) ++stats_.zero_five;
            countFlip(sign, near_sign_, stats_.near_flips);
        } else {
            near_sign_ = 0;
        }
        previous_bin_ = bin;
    }

public:
    void sample(Fsm::State before, const Fsm& fsm, const LineInfo& line, const Motor& motor, float base) {
        const uint32_t now = millis();
        if (before == Fsm::ST_ARM) {
            if (fsm.state() == Fsm::ST_START_CLEAR) {
                run_ = {};
                stats_ = {};
                stats_.available = true;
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
        // 当前采样刚完成，刚过去的时间属于上一拍，包括 TRACK -> LOST 前最后一拍。
        if (before == Fsm::ST_TRACK) {
            stats_.track_ms += ms;
            stats_.pos_ms[previous_bin_] += ms;
        }
        // 只在进出 LOST 时统计，包含搜索超时停车。用实际经过时间，避免 dt 截断。
        if (before != fsm.state()) {
            if (fsm.state() == Fsm::ST_LOST) {
                ++run_.lost_cnt;
                lost_start_ms_ = run_.elapsed_ms;
                if (run_.lost_cnt <= CAPACITY) {
                    const float pos = fsm.lastTrackPosition();
                    events_[run_.lost_cnt - 1] = {lost_start_ms_, 0, static_cast<int16_t>(lroundf(pos * 10)),
                        NO_RECOVERY, pre_l_, pre_r_, static_cast<int8_t>(pos >= 0 ? 1 : -1)};
                }
            } else if (before == Fsm::ST_LOST) {
                const uint32_t duration = run_.elapsed_ms - lost_start_ms_;
                if (run_.lost_cnt && run_.lost_cnt <= CAPACITY) {
                    Event& event = events_[run_.lost_cnt - 1];
                    event.dur_ms = duration;
                    if (fsm.state() == Fsm::ST_TRACK)
                        event.rec_pos_x10 = static_cast<int16_t>(lroundf(fsm.lastTrackPosition() * 10));
                }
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
            trackSample(before, line, motor);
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
        History history{};
        if (prefs.begin("line-log", true)) {
            read(prefs, history);
            prefs.end();
        }
        if (!history.runs[0].elapsed_ms) Serial.println("# no saved line runs");
        for (int i = 0; i < 2; ++i) {
            const Summary& s = history.runs[i];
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
        for (int i = 0; i < 2; ++i) {
            const Stats& s = history.stats[i];
            if (!s.available) continue;
            const double scale = s.track_ms ? 100.0 / s.track_ms : 0.0;
            Serial.printf("# track%d track_ms=%u diff_flips=%u near_flips=%u zero_five=%u "
                          "pos_pct[0,5,10,15,>=20,unknown]=%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                          i + 1, s.track_ms, s.flips, s.near_flips, s.zero_five,
                          s.pos_ms[CENTER]*scale, s.pos_ms[FIVE]*scale, s.pos_ms[TEN]*scale,
                          s.pos_ms[FIFTEEN]*scale, s.pos_ms[EDGE]*scale, s.pos_ms[UNKNOWN]*scale);
        }
        if (!history.stats[0].available) return;
        const unsigned total = history.runs[0].lost_cnt;
        const unsigned count = total < CAPACITY ? total : CAPACITY;
        Serial.printf("# lost_events run=1 count=%u dropped=%u\n", count, total - count);
        Serial.printf("# idx,t_ms,dur_ms,last_pos,rec_pos,pre_l,pre_r,dir\n");
        for (unsigned i = 0; i < count; ++i) {
            const Event& e = history.events[i];
            char recovered[12] = "NA";
            if (e.rec_pos_x10 != NO_RECOVERY)
                snprintf(recovered, sizeof(recovered), "%.1f", e.rec_pos_x10 / 10.0);
            Serial.printf("# %u,%u,%u,%.1f,%s,%d,%d,%+d\n", i + 1, e.t_ms, e.dur_ms,
                          e.last_pos_x10 / 10.0, recovered, e.pre_l, e.pre_r, e.dir);
        }
    }
};
