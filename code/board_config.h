#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
/* 原理图唯一引脚表：主板V1.0 + DRV8701E双驱动板。
 * 已确认接口接线；正反方向、舵机中位、车速参数仍需实车校准。
 * 默认屏幕自检，禁止电机；不自动启用原理图上的所有接口。
 */
#define CAR_SCREEN_TEST        1
#define CAR_DRIVE_ENABLE       0   // 总使能：0 禁止电机转动；1 才允许按启动键运行
#define CAR_MOTOR1_FORWARD     0   // 电机1前进时方向引脚的电平，需实车确认
#define CAR_MOTOR2_FORWARD     1   // 电机2前进电平；镜像安装可能与电机1相反
#define CAR_SERVO_CENTER_US    1520 // 舵机回中脉宽，单位微秒；S-U400标称中位，机械回中仍需校准
#define CAR_SERVO_LIMIT_US     200  // 相对中位最多偏移200微秒，限制转向幅度
#define CAR_SERVO_SIGN         1    // 纠偏方向：若转向反了，在1与-1之间切换
// Futaba S-U400：规格标称脉宽920/1520/2120us，支持周期3～30ms。
// 保留50Hz(20ms)，不使用S.BUS。机械连杆限位由CENTER/LIMIT进一步收窄。
#define CAR_SERVO_HZ           50
#define CAR_SERVO_MIN_US       920
#define CAR_SERVO_MAX_US       2120
#define CAR_SERVO_STEP_US      20 // 每10ms最多变化20us；软件限速，不是实测舵机速度
#define CAR_SERVO_KD           0  // 按相邻有效图像计算的D项，初始关闭，需实车整定
#define CAR_SERVO_KP           4    // 比例系数：偏差每增加1像素，脉宽变化4微秒

/* 速度单位统一为“编码器计数/10ms”，不假定1024线对应车轮一圈。
 * 以下为保守调试初值，非已验证参数；先确认两轮前进计数为正。
 */
#define CAR_CONTROL_MS        10
#define CAR_ENCODER1_SIGN     1
#define CAR_ENCODER2_SIGN     1
#define CAR_TARGET_COUNTS     20
#define CAR_SPEED_KP          8.0f
#define CAR_SPEED_KI          1.0f
#define CAR_SPEED_KD          0.0f
#define CAR_DUTY_LIMIT        1500 // PWM量程10000，最多15%，不自动倒转制动
#define CAR_FRAME_TIMEOUT_MS  150
#define CAR_MAIN_TIMEOUT_MS   300
#define CAR_STALL_MS          500

// 在编译期拒绝明显不合法的配置，避免错误的计数符号或PWM限幅。
#if (CAR_ENCODER1_SIGN != 1 && CAR_ENCODER1_SIGN != -1) || (CAR_ENCODER2_SIGN != 1 && CAR_ENCODER2_SIGN != -1)
#error Encoder signs must be +1 or -1
#endif
#if CAR_DUTY_LIMIT < 0 || CAR_DUTY_LIMIT > 10000 || CAR_TARGET_COUNTS <= 0
#error Invalid motor duty limit or target counts
#endif
#if CAR_CONTROL_MS != 10
#error PID gains and timing require a 10ms control period
#endif
#if CAR_SERVO_CENTER_US - CAR_SERVO_LIMIT_US < CAR_SERVO_MIN_US || CAR_SERVO_CENTER_US + CAR_SERVO_LIMIT_US > CAR_SERVO_MAX_US
#error Servo mechanical limits exceed the configured S-U400 pulse range
#endif

#if CAR_SERVO_HZ < 34 || CAR_SERVO_HZ > 333 || CAR_SERVO_STEP_US <= 0 || CAR_SERVO_LIMIT_US < 0
#error Invalid S-U400 frequency or mechanical range/slew setting
#endif
#if CAR_SERVO_SIGN != 1 && CAR_SERVO_SIGN != -1
#error Servo sign must be +1 or -1
#endif

#include "board_pins.h"

#endif
