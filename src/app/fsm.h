#pragma once
#include <Arduino.h>
#include <stdint.h>
#include "config.h"
#include "algo/line_pos.h"
#include "algo/tracker.h"
#include "app/avoider.h"

/* 顶层状态机
 *
 *   ARM ──▶ START ──▶ START_CLEAR ──▶ TRACK ──障碍──▶ AVOID
 *                   │
 *                   ├──丢线──▶ LOST ──找回──▶ TRACK
 *                   └──终点横线──▶ FINISH（停车）
 */
class Fsm {
public:
    enum State : uint8_t {
        ST_ARM = 0, ST_START, ST_START_CLEAR, ST_TRACK, ST_AVOID, ST_LOST, ST_FINISH, ST_START_TIMEOUT
    };

    using Cmd = Tracker::Cmd;   /* 与 Tracker 共用，避免两套结构体互相转换 */

    void  begin();
    void  reset();
    Cmd   update(const LineInfo& line, float dL, float dR, float dt, bool range_ready = true);

    State state() const { return st_; }
    const char* stateName() const;
    bool trackingDrive() const {
        return LINE_FOLLOW_PROFILE && (st_ == ST_TRACK || st_ == ST_LOST);
    }

    Tracker& tracker() { return trk_; }
    Avoider& avoider() { return avo_; }

    bool  finished()   const { return st_ == ST_FINISH || st_ == ST_START_TIMEOUT; }
    float runMs()      const { return run_ms_; }
    float lastTrackPosition() const { return last_pos_; } // 日志只读，保留 FSM 确认过的线位
    int8_t initialSearchDir() const {
#if LINE_FORWARD
        if (last_pos_ == 0.0f) return center_dir_;
#endif
        return last_pos_ >= 0.0f ? 1 : -1;
    }
    bool  trackLimited() const { return track_limited_; } // 本拍因线位不可信而减速或暂停
#if USE_ULTRASONIC && LINE_FORWARD
    bool  prefersLine() const { return line_priority_; }
#endif

private:
    bool stripeDetected(const LineInfo& line, float dtms, uint8_t entry_active);
    void resetStripe();
    Cmd updateStart(const LineInfo& line, float dt);
    Cmd trackLine(float pos_mm, float dt, float speed_scale = 1.0f);
    bool acceptTrackPosition(const LineInfo& line, float& pos_mm);
#if USE_ULTRASONIC
    Cmd startSonarAvoidance(const LineInfo& line, float dL, float dR);
    Cmd sonarDrive() const;
    bool sonar_hold_ = false;
    float sonar_clear_ms_ = 0;
#if LINE_FORWARD
    void preferLine();
    bool line_priority_ = false;
    float last_left_bend_ms_ = -1000, last_right_bend_ms_ = -1000;
#endif
#else
    Cmd avoidanceSteer(const LineInfo& line, float dt);
#endif
    Cmd raceRecoverTurn();
    Cmd searchSteer(float dir, float v);
    Cmd beginLostSearch();
    Cmd searchLostLine(float dir);

    State   st_      = ST_ARM;
    Tracker trk_;
    Avoider avo_;

    uint32_t boot_ms_ = 0;
    float run_ms_     = 0.0f;    /* 从识别起始横线开始累计有效控制周期 */
    float start_ms_ = 0.0f;
    float sweep_ms_ = 0.0f;
    float clear_ms_ = 0.0f;
    float race_center_ms_ = 0.0f;
    float finish_arm_narrow_ms_ = 0.0f;
    float finish_sweep_after_ms_ = 0.0f;
    uint8_t finish_full_cnt_ = 0;
    float start_obstacle_ms_ = 0.0f;
    uint8_t sweep_mask_ = 0;
    uint8_t stripe_wide_cnt_ = 0;
    bool stripe_split_seen_ = false;

    float lost_ms_       = 0.0f;
    float lost_search_ms_= 0.0f;
    bool search_reversed_ = false;
    float avoid_cd_ms_   = 0.0f;
    float last_pos_      = 0.0f;
#if LINE_FORWARD
    bool continuing_corner_ = false;
    int8_t center_dir_ = 1;
    float centered_ms_ = 0;
#endif
    float uncertain_ms_  = 0.0f;
    bool track_limited_ = false;
    float pending_pos_   = 0.0f;
    uint8_t pending_pos_frames_ = 0;

    uint8_t black_cnt_ = 0;
    uint8_t obst_cnt_  = 0;     /* 红外连续命中计数，滤掉赛段标识/计时门的闪断误触发 */
    uint8_t both_cnt_  = 0;

    /* 障碍触发的迟滞：进了触发区就锁住，等距离回到 RANGE_CLEAR_MM 以外才允许再次触发
     * 否则避障途中贴着障碍物走，会被反复触发 */
    bool obstacle_armed_ = true;
};
