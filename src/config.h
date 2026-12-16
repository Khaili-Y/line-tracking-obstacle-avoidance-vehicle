#pragma once

// 双超声波接口版扩展板。AD0/AD2 交叉由 6 芯排线的实际线序决定。
#define PIN_GRAY_ADDR_BOARD_AD0 25
#define PIN_GRAY_ADDR_BOARD_AD1 26
#define PIN_GRAY_ADDR_BOARD_AD2 27
#define PIN_GRAY_OUT 34
#define GRAY_ADDR_SWAPPED 1
#define GRAY_REVERSED 0
#define GRAY_BLACK_LEVEL 1 // 本车已实测：黑底为 1、白底为 0，上电直接使用。
#define GRAY_SETTLE_US 50
#define GRAY_PITCH_MM 10.0f

// 标定存 NVS：发 save 写一次，上电自动加载，免每次掉电重标。
// 没有有效 NVS 数据时使用已实测的黑1白0默认映射。
#define GRAY_NVS_NAMESPACE "silkcar"
#define GRAY_NVS_MAGIC     0x3847   // '8G'，防止读到未初始化或旧格式的数据

// 双超声波扩展板：US-L = H2，US-R = H1。旧红外只使用对应的 ECHO 脚。
#ifndef USE_ULTRASONIC
#define USE_ULTRASONIC 0
#endif
#ifndef LINE_FOLLOW_ONLY
#define LINE_FOLLOW_ONLY 0
#endif
#ifndef LINE_FORWARD
#define LINE_FORWARD 0
#endif
#if LINE_FOLLOW_ONLY && USE_ULTRASONIC
#error "pure line following and sonar are mutually exclusive"
#endif
#if LINE_FORWARD && !(LINE_FOLLOW_ONLY || USE_ULTRASONIC)
#error "forward search requires a PD line-following profile"
#endif
// 各 PD 环境共用循迹控制和参数。只有测距/绕障看 USE_ULTRASONIC，
// 只有纯循迹专属的日志和屏蔽障碍输入看 LINE_FOLLOW_ONLY。
#define LINE_FOLLOW_PROFILE (LINE_FOLLOW_ONLY || USE_ULTRASONIC)
// 仅比赛版上电待机，按 BOOT 后计时发车。
#define BOOT_RACE_START (LINE_FORWARD && USE_ULTRASONIC)
#define PIN_US_TRIG_L 32
#define PIN_US_TRIG_R 5
#define PIN_IR_L 33
#define PIN_IR_R 18
#define US_SLOT_US 100000UL      // 左右交替，同一个 2020 版模块间隔至少 200 ms。
#define US_ECHO_TIMEOUT_US 30000UL
#define US_STALE_US (3 * US_SLOT_US)
#define PIN_LED 2
#define PIN_BTN 0
#define IR_KIND_ANALOG 0
#define IR_KIND_DIGITAL 1
#define IR_KIND IR_KIND_DIGITAL
#define IR_DIGITAL_ACTIVE_LOW 1
constexpr uint16_t US_DEFAULT_TRIGGER_MM = LINE_FORWARD ? 150 : 300;
#define RANGE_TRIGGER_MM (USE_ULTRASONIC ? US_DEFAULT_TRIGGER_MM : 260.0f)
#define RANGE_CLEAR_MM (USE_ULTRASONIC ? US_DEFAULT_TRIGGER_MM : 420.0f)
#define RANGE_CONFIRM_CNT (USE_ULTRASONIC ? 1 : IR_CONFIRM_CNT)
#define IR_NO_TARGET 9999.0f
// 数字红外的检测状态在遥测中用等效值表示，现场距离由电位器和安装角度决定。
#define IR_DETECT_MM 200.0f
#define IR_CONFIRM_CNT 3

#define IR_LUT_SIZE 7
static const uint16_t IR_LUT_ADC[IR_LUT_SIZE] = {528, 660, 920, 1250, 1980, 2640, 4095};
static const uint16_t IR_LUT_MM[IR_LUT_SIZE] = {800, 600, 400, 300, 200, 150, 100};

// 实车排线：驱动板 RX 接扩展板标 RX 的 GPIO16，固件把该脚映射为发送。
// GPIO17 为接收脚；若接驱动板的 5 V TX，仍需先降电平。
#define PIN_MOTOR_TX 16
#define PIN_MOTOR_RX 17
#define MOTOR_UART_BAUD 115200
#define MOTOR_FRAME_MS (LINE_FOLLOW_PROFILE ? 10 : 20)

// A 左前、B 右前、C 左后、D 右后。更换右前电机后，实测四路均为负值前进。
#define MOTOR_DIR_A -1
#define MOTOR_DIR_B -1
#define MOTOR_DIR_C -1
#define MOTOR_DIR_D -1

/* 左右差速修正（T28）。V4.3 把电机孔由 φ1.5 放大到 φ2.0 配 M2 自攻，
 * 单边间隙多 0.25mm，四个电机座的装配角度可能不平行 → 空载直行会跑偏。
 * 修正取乘法（乘在单侧命令上，不是加法）：停车时不留残余量，也不会改变
 * 差速的相对关系。默认 1.00 = 不修正。
 * 现场用 set triml 1.03 / set trimr 0.97 在线试，找准了再写回这里。 */
#define MOTOR_TRIM_L 1.00f
#define MOTOR_TRIM_R 1.00f

// 两种固件都使用驱动板的完整千分比范围。
#define MOTOR_MAX_PWM 1000
#define LINE_FOLLOW_MOTOR_START_PWM 210   // 千分比，地面实车起转阈值待测
#define LINE_FOLLOW_MOTOR_MAP_END_PWM 295 // ≥ 此值保持原目标 PWM
#define MOTOR_SLEW 6
#define LINE_FOLLOW_TURN_SLEW 24       // 循迹每 5 ms 的逻辑 PWM 步进
#define LINE_FORWARD_TURN_SLEW 40      // 大差速入弯，保留换向过零
constexpr int LINE_FORWARD_REVERSE_SLEW = 90;  // 只在循线内轮需反转时加快收轮
constexpr int LINE_FORWARD_OUTER_PWM = 560;
constexpr int LINE_FORWARD_INNER_PWM = -520;
#define LINE_FOLLOW_RETURN_SLEW 60     // 两侧目标均非负且正在卸掉原差速
#define LINE_FOLLOW_CRUISE_PWM 280    // 一侧已达到巡航速度时，正转指令直接透传
#define RACE_DECEL_STEP 32  // 每 5 ms 最多收回 3.2 个百分点。

/* 总占空比软限流（T26）。四台 N20 堵转合计约 2.7A，而驱动板能否承载未实测。
 * |L|+|R| 超过这个值就等比削两侧。按 MOTOR_MAX_PWM 的 85% 取，
 * 只在四轮一起接近满值时生效。 */
#define MOTOR_SUM_MAX (2 * MOTOR_MAX_PWM * 85 / 100)

#define MOTOR_TEST_MS 1000   // 架空逐轮点动固定一秒，计时由 ESP32 执行。
constexpr float WHEEL_DIAMETER_MM = 45.0f;
constexpr float MOTOR_RATED_RPM = 500.0f;
constexpr float MOTOR_RATED_V = 6.0f;
constexpr float BATTERY_FULL_V = 8.4f; // 2S 锂电池
constexpr float ESTIMATED_MAX_MMPS =
    WHEEL_DIAMETER_MM * 3.14159265f * MOTOR_RATED_RPM / 60.0f *
    (BATTERY_FULL_V / MOTOR_RATED_V) * (MOTOR_MAX_PWM / 1000.0f);
// 2S 满电 8.4 V，70% 指令对应理想平均电压约 5.9 V。
#define CTRL_PERIOD_US 5000
// 纯循迹和双超声都使用左侧数值，右侧仍是 esp32dev 红外版。
#define V_BASE_DEFAULT (LINE_FOLLOW_PROFILE ? 0.34f : 0.70f)
#define KP_DEFAULT (LINE_FOLLOW_PROFILE ? 1.55f : 5.0f)
#define KD_DEFAULT (LINE_FOLLOW_PROFILE ? 0.16f : 0.025f)
#define CURVE_REF_MM 10.0f
#define V_AVOID (USE_ULTRASONIC ? 0.23f : 0.103f)  // 超声试车档需在地面复核能否持续移动。
#define AVOID_BASE_V_MAX 0.12f // 红外版偏置循迹

// 丢线搜索基准与转向差速，保证在四驱地面阻力下能转得动。
#define V_SEARCH ((LINE_FOLLOW_PROFILE ? 10.0f : 100.0f) / MOTOR_MAX_PWM)
#define RACE_D_FILTER_SEC 0.025f
#define STEER_MAX 100
#define CURVE_DERATE 0.35f
#define LINE_FOLLOW_TURN_RATIO 0.65f  // 避障等非分级模式下的弯道基础缩放。
#define LINE_FOLLOW_TURN_BLEND_MM 5.0f

// 循迹分级转向：缓弯外侧略快、内侧慢转；急弯外侧正转、内侧反转。
#define TURN_DEADBAND_DEMAND    0.05f  // demand = |u|/STEER_MAX；约 ±1 mm 内直行
#define TURN_SHARP_DEMAND       0.55f  // 红外版急弯过渡起点
#define GENTLE_OUTSIDE_RATIO    1.15f  // 缓弯外侧最大增速倍数
#define GENTLE_INSIDE_MIN       0.20f  // 缓弯末端内侧保留比例（慢速正转）
#define SHARP_OUTSIDE_MIN_RATIO 1.15f  // 急弯起始外侧正转倍数
#define SHARP_OUTSIDE_MAX_RATIO 1.25f  // 急弯满偏外侧正转倍数
#define SHARP_REVERSE_MIN_RATIO 0.35f  // 急弯起始内侧反转倍数
#define SHARP_REVERSE_MAX_RATIO 0.65f  // 急弯满偏内侧反转倍数
#define SHARP_OUTSIDE_FLOOR     450    // 急弯外侧保底正转 PWM（兼顾低速起步档）
#define SHARP_REVERSE_FLOOR     280    // 急弯内侧保底反转 PWM（克服四轮搓地阻力）

#define LINE_WEIGHT_MIN 0.15f
#define LOST_SUM_W 0.80f
#define ALLBLACK_MIN 0.85f
#define FINISH_BLACK_N 6
#define ALLBLACK_HOLD 3

// 轮外宽 152mm，沿用原清单的 32.5mm 余量。探头外伸与绕障时序现场复核。
#define AVOID_SHIFT_MM 108.5f
#define AVOID_SHIFT_RATE 230.0f
// 轮外长 143mm，最大障碍深 150mm。低速绕障暂按约 350mm 的通过距离整定。
#define AVOID_BLIND_MS 2500
#define AVOID_TIMEOUT_MS 5500
#define AVOID_COOLDOWN_MS (USE_ULTRASONIC ? 500 : 450)
#if USE_ULTRASONIC
// 双超声试车初值，时间单位 ms，差速为单侧 PWM 千分比。尚待地面标定。
constexpr uint16_t US_FORWARD_PASS_MS = 1500; // 比赛版普通绕障回正后的直行时间
struct AvoidParams {
    uint16_t dist = US_DEFAULT_TRIGGER_MM;
    uint16_t t1 = 600;
    uint16_t t2 = 600;
    uint16_t t3 = LINE_FORWARD ? US_FORWARD_PASS_MS : 2200;
    uint16_t search = 35;
    uint16_t gap = LINE_FORWARD ? 280 : 140;  // 比赛版按固定时间斜行，不随转出比例缩短

    bool valid() const {
        return dist >= 150 && dist <= 350 && t1 >= 100 && t1 <= 900 &&
               t2 >= 100 && t2 <= 900 && t3 >= 300 && t3 <= 3200 &&
               search >= 25 && search <= 150 && gap <= 300;
    }
    float warningMm() const { return dist + 80.0f; }
};
constexpr float US_STOP_MM = 80.0f;
constexpr float US_MANEUVER_SPEED = 0.28f; // 扫线基准，不限制正常循迹速度
constexpr float US_PASS_SPEED = 0.33f;
// 15 cm 档只在转出与回正时加强差速，给两次超声采样之间走过的距离留余量。
constexpr int US_OUTER_PWM = LINE_FORWARD ? 410 : 380;
constexpr int US_INNER_PWM = LINE_FORWARD ? -200 : 0;
constexpr int US_TURN_DIFF = (US_OUTER_PWM - US_INNER_PWM) / 2;
constexpr float US_EDGE_MM = 2.0f * GRAY_PITCH_MM;
constexpr float US_DEPART_MS = 20.0f;
constexpr float US_SEEK_MS = 1100.0f;
constexpr float US_RETRY_MS = 650.0f;
constexpr float US_SETTLE_MS = 180.0f;
constexpr float US_RECOVER_LIMIT_MS = 2600.0f;
#endif
#define AVOID_RECOVER_CONFIRM_FRAMES 12  // 以 5 ms 控制周期连续确认约 60 ms
#define SEARCH_STEER (LINE_FOLLOW_PROFILE ? 370 : 250)

// 两个循迹环境均要求五路持续压黑两秒，双超声还需通过前方测距检查。
#define ARM_WAIT_MS 2000
#define LINE_FOLLOW_START_BLACK_N 5
#define START_V_MAX (LINE_FOLLOW_PROFILE ? 0.12f : 0.35f)
#define RACE_ACCEL_CENTER_MS 400  // 过线后，黑线连续居中才开放比赛直行档。
#define RACE_ACCEL_CENTER_MM (0.5f * GRAY_PITCH_MM)
#define START_CLEAR_REF_PWM 120.0f  // 车尾过线的时间基准对应 12% 占空比。
#define START_FIND_MS 2400    // 从线外寻找起始横线，超时停车
#define STRIPE_SWEEP_MS 500   // 覆盖约 30° 斜扫；默认速度下的窗口，低速时按比例延长
#define START_STRAIGHT_EXIT_MS 100 // 连续看到正常线后再接入差速转向
#define START_CLEAR_MS 1800   // 等效 12% PWM 的前进时间，实车复核车尾是否过线
#define START_CLEAR_TIMEOUT_MS 9000
#define START_GAP_MS 550      // 离开横线后，允许短暂的白底间隙
#define START_OBSTACLE_MS 100 // 过滤计时门等短脉冲，持续有障碍则暂停起步
#define LOST_CONFIRM_MS (LINE_FOLLOW_PROFILE ? 60 : 45) // 5 ms 周期下循迹档第 65 ms 进入
#define RACE_KEEP_TURN_MS 250  // 短暂丢线时延续最近一次窄线方向。
#define LOST_REVERSE_MS (LINE_FOLLOW_PROFILE ? 1450 : 900)
#define LOST_GIVEUP_MS 9000

#define LINE_FOLLOW_START_RETRY_MS 4000
#define LINE_FOLLOW_LOST_GIVEUP_MS 2800
#define LINE_FOLLOW_FINISH_ARM_MS 16000 // 基准速度下从发车算起，按实际设定的基准速度反比缩放
#define LINE_FOLLOW_FINISH_SWEEP_MS 250 // 仅限循迹终点，不改变找起点的扫描窗口
#define LINE_FOLLOW_FINISH_COOLDOWN_MS 500 // 回线后只允许连续高覆盖黑带停车
#define LINE_FOLLOW_FINISH_NARROW_MS 100  // 等待结束后，在连续窄线上开放终点判定。

/* ---------------------------------------------------------------------
 * 调试开关
 *   1 = 额外开放 raw / ir / m / mp / test / moff / led / tele / batt / help
 *   0 = 只留 calw / calb / save / start / stop / get / set（比赛档）
 * 改完要重新编译烧录才生效。比赛前务必改回 0。
 * ------------------------------------------------------------------- */
#ifndef DEBUG_CMDS
#define DEBUG_CMDS 1
#endif

/* ---------------------------------------------------------------------
 * 电池电压监测与占空比补偿（T25）
 *
 * 按 BATT_REF_V / V_now 补偿电池掉压，参数以本车2S电池为基准。
 *
 * 前提：拓展板上确实有 VIN 分压网络，且分压点接进了某个 ADC1 脚。
 * 判据见《填参与调试手册》S2.4。没接就是没有。读数超出 VALID 区间时判
 * "未接"并恒返回 1.0，不拿假读数去改输出。
 * ------------------------------------------------------------------- */
#define BATT_SENSE_ENABLE 0        /* 分压点接好并量过电压后再改成 1 */
#define PIN_VBAT          35       /* 仅 BATT_SENSE_ENABLE=1 时有意义，必须 ADC1 */
#define BATT_REF_V        7.4f     /* 2S 标称工作电压，启用前应实测整定 */
#define BATT_LOW_V        6.4f     /* 低于此值只在遥测里报警，不停车 */
#define BATT_VALID_MIN    5.5f     /* 低于此值判读数无效 */
#define BATT_VALID_MAX    9.0f     /* 高于此值判读数无效（2S 满电8.4V） */
#define BATT_DIV_RATIO    11.0f    /* 分压比 = V电池 / V引脚，实测填 T25 */
#define BATT_PERIOD_MS    500      /* 采样周期，电压不会突变 */
#define BATT_COMP_MIN     0.85f    /* 补偿系数限幅，防止把占空比推爆 */
#define BATT_COMP_MAX     1.20f
