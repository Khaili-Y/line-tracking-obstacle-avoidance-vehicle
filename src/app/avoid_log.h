#pragma once
#include <Preferences.h>
#include <string.h>
#include "app/fsm.h"
#include "bsp/motor.h"

// 双超声脱机试跑。行驶中只记 RAM，停车发出刹车指令后保存最近一次记录。
class AvoidLog {
    struct Event {
        uint32_t ms;
        uint16_t left, right;
        int16_t pwm_l, pwm_r;
        uint8_t mask;
        char state[16];
    };
    static constexpr unsigned capacity = 48;
    struct Record {
        uint16_t min_l = 9999, min_r = 9999;
        uint32_t triggers = 0, count = 0;
        Event events[capacity]{};
    } data_;
    bool running_ = false;
#if LINE_FORWARD
    bool had_obstacle_ = false;
#endif

public:
    void sample(Fsm& fsm, const Motor& motor, uint8_t mask, float left, float right) {
        if (fsm.state() == Fsm::ST_ARM) return;
        if (!running_) {
            data_ = Record{};
            running_ = true;
#if LINE_FORWARD
            had_obstacle_ = false;
#endif
        }
#if LINE_FORWARD
        if (fsm.state() == Fsm::ST_AVOID || fsm.prefersLine()) had_obstacle_ = true;
#endif
        if (left < data_.min_l) data_.min_l = uint16_t(left);
        if (right < data_.min_r) data_.min_r = uint16_t(right);
        const char* name = fsm.stateName();
        const uint32_t ms = uint32_t(fsm.runMs());
        if (data_.count) {
            const auto& last = data_.events[(data_.count - 1) % capacity];
            const bool periodic = fsm.state() == Fsm::ST_AVOID ||
                (LINE_FORWARD && fsm.state() == Fsm::ST_START_CLEAR);
            if (!strcmp(last.state, name) && (!periodic || ms - last.ms < 250)) return;
        }
        auto& e = data_.events[data_.count++ % capacity];
        e.ms = ms;
        e.left = uint16_t(left);
        e.right = uint16_t(right);
        e.pwm_l = motor.sentLeft();
        e.pwm_r = motor.sentRight();
        e.mask = mask;
        snprintf(e.state, sizeof(e.state), "%s", name);
    }

    void triggered() { ++data_.triggers; }

    void save() {
        if (!running_) return;
        running_ = false;
        Preferences nvs;
        if (!nvs.begin("silk-avoid", false)) return;
        if (nvs.putBytes("last1", &data_, sizeof(data_)) != sizeof(data_))
            Serial.println("# avoidlog save failed");
#if LINE_FORWARD
        // 另留最近一次确实遇障的试跑，后续空场或起步超时不覆盖它。行驶中不写闪存。
        if (had_obstacle_ && nvs.putBytes("near1", &data_, sizeof(data_)) != sizeof(data_))
            Serial.println("# nearlog save failed");
#endif
        nvs.end();
    }

    void print(bool obstacle_run = false) {
        if (running_) return;
        Preferences nvs;
        if (!nvs.begin("silk-avoid", true)) return;
        const bool ok = nvs.getBytes(obstacle_run ? "near1" : "last1", &data_, sizeof(data_)) == sizeof(data_);
        nvs.end();
        if (!ok) {
            Serial.println(obstacle_run ? "# no saved nearlog" : "# no saved avoidlog");
            return;
        }
        Serial.printf("# %s triggers=%lu minL=%u minR=%u  ms state L R gray sentL sentR\n",
                      obstacle_run ? "nearlog" : "avoidlog",
                      (unsigned long)data_.triggers, data_.min_l, data_.min_r);
        const uint32_t start = data_.count > capacity ? data_.count - capacity : 0;
        for (uint32_t i = start; i < data_.count; ++i) {
            const auto& e = data_.events[i % capacity];
            Serial.printf("# %lu %.15s %u %u %02X %d %d\n", (unsigned long)e.ms,
                          e.state, e.left, e.right, e.mask, e.pwm_l, e.pwm_r);
        }
    }
};
