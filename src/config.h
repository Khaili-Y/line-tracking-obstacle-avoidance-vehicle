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

// 控制量为 PWM 千分比。每个轮子的限幅覆盖循迹、差速、回线与倒转。
#define MOTOR_MAX_PWM 240
#define MOTOR_SLEW 6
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
