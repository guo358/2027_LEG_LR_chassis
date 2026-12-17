//
// Created by GZX on 2026/12/13.
//

#ifndef BALANCED_INFANTRY_ANGLE_TEST_H
#define BALANCED_INFANTRY_ANGLE_TEST_H

#include <stdint.h>

typedef struct
{
    uint32_t timestamp_ms;

    /* 原始反馈与主工程RM26映射中间量 */
    float raw_pos_back;        /* 右后关节0x001原始位置 (rad) */
    float raw_pos_ahead;       /* 右前关节0x002原始位置 (rad) */
    float raw_speed_back;      /* 0x001原始角速度 (rad/s) */
    float raw_speed_ahead;     /* 0x002原始角速度 (rad/s) */
    float raw_delta_back;      /* 0x001相对CAD参考姿态的角度变化 (rad) */
    float raw_delta_ahead;     /* 0x002相对CAD参考姿态的角度变化 (rad) */
    int8_t raw_motion_sign_back;  /* 最近采样运动方向：+1/-1/0 */
    int8_t raw_motion_sign_ahead; /* 最近采样运动方向：+1/-1/0 */

    float hip_q1;              /* 模型q1：OE/大腿/右前0x002 (rad) */
    float hip_q2;              /* 模型q2：OB侧输入/右后0x001 (rad) */
    float d_hip_q1;            /* q1角速度 (rad/s) */
    float d_hip_q2;            /* q2角速度 (rad/s) */

    /* 与主工程共用RM26标定表解算出的轮心姿态 */
    float wheel_x;             /* 轮心相对髋轴的x坐标 (m) */
    float wheel_y;             /* 轮心相对髋轴的y坐标 (m) */
    double L;                  /* 虚拟腿长 (m) */
    double phi0;               /* 虚拟腿摆角 (rad) */
    double d_L;                /* 虚拟腿长变化率 (m/s) */
    double d_phi0;             /* 虚拟腿摆角角速度 (rad/s) */

    int32_t model_status;      /* rm26_leg_status_e */
    uint8_t model_valid;

    /* 标定测试始终保持零力矩 */
    float cmd_tor_back;
    float cmd_tor_ahead;
    uint8_t online_back;       /* 0x001 */
    uint8_t online_ahead;      /* 0x002 */
    uint8_t motors_online;

    /* 关节力矩正负方向测试输出：motor_id 1=0x001，2=0x002。 */
    uint8_t sign_test_motor_id;
    uint8_t sign_test_phase;
    float sign_test_torque_cmd;
    float sign_test_position;
    float sign_test_speed;
    uint8_t sign_test_status;
    float sign_test_other_speed;
} angle_test_t;

extern angle_test_t angle_test;

void angle_test_init(void);
uint8_t angle_test_update(void);
void angle_test_step(void);
void angle_test_sign_test_step(void);
/* 零力矩编码器正方向观测：手动转动机构，观察原始角度/角速度符号。 */
void angle_test_encoder_direction_step(void);
/* 零力矩轮心方向观测：手动沿实际定义的逆时针方向移动轮心，观察
 * wheel_x、wheel_y 和 theta 的变化。 */
void angle_test_manual_wheel_ccw_step(void);
/* 直接向0x001和0x002同时发送+1.0 Nm，用于确认CAN力矩符号。 */
void angle_test_can_torque_sign_step(void);
const angle_test_t *angle_test_get_measure_point(void);

#endif //BALANCED_INFANTRY_ANGLE_TEST_H
