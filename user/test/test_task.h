//
// Created by GZX on 2026/12/11.
//

#ifndef BALANCED_INFANTRY_TEST_TASK_H
#define BALANCED_INFANTRY_TEST_TASK_H

/*
 * 1: 仅运行所选单腿测试，不创建底盘控制任务，并禁止 send_task 下发底盘关节力矩
 * 0: 正常运行底盘控制
 */
#ifndef ONE_LEG_TEST_ENABLE
#define ONE_LEG_TEST_ENABLE 0
#endif

/* 1: select left-leg zero-torque encoder/reference observation in test mode.
 * 0: retain the existing right-leg test selection below. */
#ifndef LEFT_LEG_CALIBRATION_ENABLE
#define LEFT_LEG_CALIBRATION_ENABLE 1
#endif

/*
 * 1: 运行零力矩编码器正方向观测函数 angle_test_encoder_direction_step()
 * 0: 运行原有 motor_test_zero_torque_step() 观测模式
 */
#ifndef ENCODER_DIRECTION_TEST_ENABLE
#define ENCODER_DIRECTION_TEST_ENABLE 1
#endif

/*
 * 1: 零力矩手动轮心方向测试：手动沿实际逆时针方向小幅移动轮心，
 *    通过USB观察 wheel_x、wheel_y、theta。
 * 0: 不运行该模式。
 */
#ifndef MANUAL_WHEEL_CCW_TEST_ENABLE
#define MANUAL_WHEEL_CCW_TEST_ENABLE 0
#endif

/*
 * 1: 运行双电机+1.0 Nm CAN力矩符号测试（高风险，默认关闭）
 * 0: 不运行CAN力矩符号测试
 */
#ifndef CAN_TORQUE_SIGN_TEST_ENABLE
#define CAN_TORQUE_SIGN_TEST_ENABLE 0
#endif

/*
 * 1: run the right-leg analytic wheel-position test
 * 0: keep the wheel-position test disabled
 */
#ifndef WHEEL_POSITION_TEST_ENABLE
#define WHEEL_POSITION_TEST_ENABLE 0
#endif

/*
 * 1: smooth right-wheel sweep: y=+0.15 m, x=-0.10 -> +0.10 -> -0.10 m,
 *    with one complete cycle taking about 10 s.
 * 0: do not run the sweep test.
 */
#ifndef WHEEL_X_SWEEP_TEST_ENABLE
#define WHEEL_X_SWEEP_TEST_ENABLE 0
#endif

/* Right-leg wheel target in control coordinates, metres. */
#define WHEEL_POSITION_TEST_TARGET_X_M 0.10f
#define WHEEL_POSITION_TEST_TARGET_Y_M 0.15f

#define ONE_LEG_TEST_START_DELAY_MS 300U
#define ONE_LEG_TEST_TASK_PERIOD_MS 1U

void test_task(void *argument);

#endif //BALANCED_INFANTRY_TEST_TASK_H
