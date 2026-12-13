//
// Created by GZX on 2026/12/13.
//

#ifndef BALANCED_INFANTRY_ANGLE_TEST_H
#define BALANCED_INFANTRY_ANGLE_TEST_H

#include <stdint.h>

typedef struct
{
    /*
     * 测试模型统一坐标：
     *   原点: 腿旋转固定轴
     *   +x  : 车尾方向
     *   +y  : 竖直向下
     *   phi1: 从+x向+y旋转为正
     *
     * 因此车尾方向对应phi0=0，竖直向下对应phi0=+pi/2，
     * 车头方向对应phi0=pi。
     */

    /*
     * 电机原始角 -> 虚拟二连杆关节角的仿射映射参数。
     *
     * common = (raw_pos_ahead + raw_pos_back) / 2
     * delta  =  raw_pos_ahead - raw_pos_back
     *
     * phi1 = a11 * common + a12 * delta + b1
     * phi4 = a21 * common + a22 * delta + b2
     *
     * 六个参数可在调试器或 angle_test_set_mapping() 中在线调整。
     */
    float a11;
    float a12;
    float b1;
    float a21;
    float a22;
    float b2;

    /* 原始反馈与中间量 */
    float raw_pos_back;        /* 右后关节0x001原始位置 (rad) */
    float raw_pos_ahead;       /* 右前关节0x002原始位置 (rad) */
    float common;              /* 两路电机角的共同运动量 (rad) */
    float delta;               /* raw_pos_ahead - raw_pos_back (rad) */

    /* 映射后的虚拟串联二连杆关节状态 */
    float phi1;                /* 虚拟大腿绝对角 (rad) */
    float phi4;                /* 虚拟膝相对角 (rad) */
    float d_phi1;              /* 映射后的phi1角速度 (rad/s) */
    float d_phi4;              /* 映射后的phi4角速度 (rad/s) */

    /* 当前连杆模型解算结果，仅用于标定观测 */
    double L;                  /* 虚拟腿长 (m) */
    double phi0;               /* 虚拟腿摆角，模型+x向+y为正 (rad) */
    double d_L;                /* 虚拟腿长变化率 (m/s) */
    double d_phi0;             /* 虚拟腿摆角角速度 (rad/s) */

    /* 标定测试始终保持零力矩 */
    float cmd_tor_back;
    float cmd_tor_ahead;
    uint8_t motors_online;
} angle_test_t;

extern angle_test_t angle_test;

void angle_test_init(void);
void angle_test_step(void);
void angle_test_set_mapping(float a11,
                            float a12,
                            float b1,
                            float a21,
                            float a22,
                            float b2);
const angle_test_t *angle_test_get_measure_point(void);

#endif //BALANCED_INFANTRY_ANGLE_TEST_H
