#pragma once

// 双超声波接口版扩展板。AD0/AD2 交叉由 6 芯排线的实际线序决定。
#define PIN_GRAY_ADDR_BOARD_AD0 25
#define PIN_GRAY_ADDR_BOARD_AD1 26
#define PIN_GRAY_ADDR_BOARD_AD2 27
#define PIN_GRAY_OUT 34
#define GRAY_ADDR_SWAPPED 1
#define GRAY_REVERSED 0
#define GRAY_SETTLE_US 50
#define GRAY_PITCH_MM 10.0f

// 标定存 NVS：发 save 写一次，上电自动加载，免每次掉电重标。
// 改动命名空间或键名会让已存的标定失效（下次上电 cal=0，需重标）。
#define GRAY_NVS_NAMESPACE "silkcar"
#define GRAY_NVS_MAGIC     0x3847   // '8G'，防止读到未初始化或旧格式的数据

// MH-B 数字红外接超声波口的 ECHO 脚，TRIG 留空。
#define PIN_IR_L 33
#define PIN_IR_R 18
#define PIN_LED 2
#define PIN_BTN 0
#define IR_KIND_ANALOG 0
#define IR_KIND_DIGITAL 1
#define IR_KIND IR_KIND_DIGITAL
#define IR_DIGITAL_ACTIVE_LOW 1
#define IR_TRIGGER_MM 260.0f
#define IR_CLEAR_MM 420.0f
#define IR_NO_TARGET 9999.0f
// 数字红外的检测状态在遥测中用等效值表示，现场距离由电位器和安装角度决定。
#define IR_DETECT_MM 200.0f
#define IR_CONFIRM_CNT 3

#define IR_LUT_SIZE 7
static const uint16_t IR_LUT_ADC[IR_LUT_SIZE] = {528, 660, 920, 1250, 1980, 2640, 4095};
static const uint16_t IR_LUT_MM[IR_LUT_SIZE] = {800, 600, 400, 300, 200, 150, 100};

// 按原理图的 ESP32 侧 TX/RX 定义。接线前核对驱动板端，5 V TX 需降电平。
#define PIN_MOTOR_TX 17
#define PIN_MOTOR_RX 16
#define MOTOR_UART_BAUD 115200
#define MOTOR_FRAME_MS 20

// A 左前、B 右前、C 左后、D 右后。按驱动手册，四路正值时车向前。
#define MOTOR_DIR_A 1
#define MOTOR_DIR_B 1
#define MOTOR_DIR_C 1
#define MOTOR_DIR_D 1

/* 左右差速修正（T28）。V4.3 把电机孔由 φ1.5 放大到 φ2.0 配 M2 自攻，
 * 单边间隙多 0.25mm，四个电机座的装配角度可能不平行 → 空载直行会跑偏。
 * 修正取乘法（乘在单侧命令上，不是加法）：停车时不留残余量，也不会改变
 * 差速的相对关系。默认 1.00 = 不修正。
 * 现场用 set triml 1.03 / set trimr 0.97 在线试，找准了再写回这里。 */
#define MOTOR_TRIM_L 1.00f
#define MOTOR_TRIM_R 1.00f

// 控制量为 PWM 千分比。每个轮子的限幅覆盖循迹、差速、回线与倒转。
//
// ⚠ 240（24%）是按 2S 7.4V 整定的：8.4V × 24% ≈ 2.0V，车速约 0.40 m/s。
//   实物电池是 3S 1300mAh，同一档位下电机端约 3.0V，车速会到约 0.59 m/s。
//   而 AVOID_BLIND_MS / START_CLEAR_MS 全是照 0.40 m/s 整定的，套到 3S 上
//   会早停 50%，避障必然撞。3S 要回到 6V 额定应取 12.6 × 48% ≈ 600。
//   先按 1m 计时标定实际车速（T13），再定这个值，别直接改。
#define MOTOR_MAX_PWM 240
#define MOTOR_SLEW 6

/* 总占空比软限流（T26）。四台 N20 堵转合计约 2.7A，而驱动板能否承载未实测。
 * |L|+|R| 超过这个值就等比削两侧。按 MOTOR_MAX_PWM 的 85% 取，
 * 只在四轮一起接近满值时生效：正常循迹是 12% 档（约 120+120），碰不到。 */
#define MOTOR_SUM_MAX (2 * MOTOR_MAX_PWM * 85 / 100)

constexpr float WHEEL_DIAMETER_MM = 45.0f;
constexpr float MOTOR_RATED_RPM = 500.0f;
constexpr float MOTOR_RATED_V = 6.0f;
constexpr float BATTERY_FULL_V = 8.4f; // 2S 锂电池
constexpr float ESTIMATED_MAX_MMPS =
    WHEEL_DIAMETER_MM * 3.14159265f * MOTOR_RATED_RPM / 60.0f *
    (BATTERY_FULL_V / MOTOR_RATED_V) * (MOTOR_MAX_PWM / 1000.0f);
static_assert(MOTOR_MAX_PWM > 0 && ESTIMATED_MAX_MMPS < 500.0f,
              "PWM cap exceeds the estimated speed budget");

// set v 的 1.0 对应上面的 PWM 限幅。默认 0.50 对应 12% PWM。
#define CTRL_PERIOD_US 5000
#define V_BASE_DEFAULT 0.50f
#define V_AVOID 0.43f
#define V_SEARCH 0.23f
#define KP_DEFAULT 2.5f
#define KD_DEFAULT 0.025f
#define STEER_MAX 100
#define CURVE_REF_MM 40.0f
#define CURVE_DERATE 0.35f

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
#define AVOID_COOLDOWN_MS 450
#define SEARCH_STEER 60

// 收到启动命令后留两秒放车。复位后一直停车，直到黑白校准并明确启动。
#define ARM_WAIT_MS 2000
#define START_V_MAX 0.50f     // 起步阶段最多 12% PWM
#define START_FIND_MS 2400    // 从线外寻找起始横线，超时停车
#define STRIPE_SWEEP_MS 400   // 允许斜交横线在短时间内扫过多路探头
#define START_STRAIGHT_EXIT_MS 100 // 连续看到正常线后再接入差速转向
#define START_CLEAR_MS 1800   // 等效 12% PWM 的前进时间，实车复核车尾是否过线
#define START_CLEAR_TIMEOUT_MS 9000
#define START_GAP_MS 550      // 离开横线后，允许短暂的白底间隙
#define START_OBSTACLE_MS 100 // 过滤计时门等短脉冲，持续有障碍则暂停起步
#define LOST_CONFIRM_MS 45
#define LOST_REVERSE_MS 900
#define LOST_GIVEUP_MS 9000

/* ---------------------------------------------------------------------
 * 调试开关
 *   1 = 额外开放 raw / ir / m / mp / moff / led / tele / save / batt / help
 *   0 = 只留 calw / calb / start / stop / get / set（比赛档）
 * 改完要重新编译烧录才生效。比赛前务必改回 0。
 * ------------------------------------------------------------------- */
#define DEBUG_CMDS 1

/* ---------------------------------------------------------------------
 * 电池电压监测与占空比补偿（T25）
 *
 * 3S 从 12.6V 掉到 10.5V，同样的命令车速掉 17%。避障盲走时长是按固定速度
 * 整定的，掉压就会提前或滞后，所以按 BATT_REF_V / V_now 等比放大占空比。
 *
 * 前提：拓展板上确实有 VIN 分压网络，且分压点接进了某个 ADC1 脚。
 * 判据见《填参与调试手册》S2.4。没接就是没有。读数超出 VALID 区间时判
 * "未接"并恒返回 1.0，不拿假读数去改输出。
 * ------------------------------------------------------------------- */
#define BATT_SENSE_ENABLE 0        /* 分压点接好并量过电压后再改成 1 */
#define PIN_VBAT          35       /* 仅 BATT_SENSE_ENABLE=1 时有意义，必须 ADC1 */
#define BATT_REF_V        12.0f    /* 补偿零点：接近满电的工作电压 */
#define BATT_LOW_V        10.2f    /* 低于此值只在遥测里报警，不停车 */
#define BATT_VALID_MIN    8.0f     /* 低于此值判"未接" */
#define BATT_VALID_MAX    13.5f    /* 高于此值判"未接"（3S 满电 12.6） */
#define BATT_DIV_RATIO    11.0f    /* 分压比 = V电池 / V引脚，实测填 T25 */
#define BATT_PERIOD_MS    500      /* 采样周期，电压不会突变 */
#define BATT_COMP_MIN     0.85f    /* 补偿系数限幅，防止把占空比推爆 */
#define BATT_COMP_MAX     1.20f
