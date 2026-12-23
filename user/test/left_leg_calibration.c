#include "left_leg_calibration.h"

#include "main.h"
#include "fdcan.h"
#include "CAN_receive.h"
#include "rm26_leg_model.h"
#include "rm26_leg_parameters.h"

left_leg_calibration_t left_leg_calibration;
static const Joint_Motor_t *left_ahead;
static const Joint_Motor_t *left_back;
static rm26_leg_model_t observation_model;

static void left_send_control(uint16_t id, uint8_t command)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU,
                       0xFFU, 0xFFU, 0xFFU, command};
    if (id != 0x003U && id != 0x004U) return;
    header.Identifier = id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = 8U;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
}

void left_leg_calibration_send_init(uint16_t id)
{
    left_send_control(id, 0xFCU);
}

void left_leg_calibration_send_enable(uint16_t id)
{
    left_send_control(id, 0xFBU);
}

static void left_zero_torque(void)
{
    CAN_cmd_joint3(0.0f);
    CAN_cmd_joint4(0.0f);
    CAN_cmd_joint1(0.0f);
    CAN_cmd_joint2(0.0f);
    CAN_cmd_wheel_left(0);
    CAN_cmd_wheel_right(0);
}

static uint8_t left_online(void)
{
    return (uint8_t)(left_ahead != NULL && left_back != NULL
                     && left_ahead->Status == 1U && left_back->Status == 1U);
}

void left_leg_calibration_init(void)
{
    rm26_leg_input_mapping_t q1 = g_rm26_leg_robot_parameters.left.input[0];
    rm26_leg_input_mapping_t q2 = g_rm26_leg_robot_parameters.left.input[1];
    rm26_leg_status_e status;

    left_ahead = get_joint_left_ahead_measure_point();
    left_back = get_joint_left_back_measure_point();
    left_leg_calibration.reference_ahead_rad = -1.482224f;
    left_leg_calibration.reference_back_rad = -0.433166f;
    left_leg_calibration.offset_ahead_rad = q2.offset_rad;
    left_leg_calibration.offset_back_rad = q1.offset_rad;
    left_leg_calibration.direction_ahead = (int8_t)q2.direction;
    left_leg_calibration.direction_back = (int8_t)q1.direction;
    /* Observation-only copies: do not enable formal control or claim that
     * either CAN torque sign has been validated. */
    q1.torque_command_sign = 1.0f;
    q2.torque_command_sign = 1.0f;
    q1.configured = 1U;
    q2.configured = 1U;
    status = rm26_leg_model_init(&observation_model,
        &g_rm26_leg_robot_parameters.left.linkage, &q1, &q2);
    left_leg_calibration.model_status = status;
    left_leg_calibration.reference_captured = (uint8_t)(status == RM26_LEG_OK);
    left_zero_torque();
}

void left_leg_calibration_step(void)
{
    rm26_leg_pose_t pose;
    float d_length, d_theta;
    left_leg_calibration.timestamp_ms = HAL_GetTick();
    left_leg_calibration.online_ahead = (uint8_t)(left_ahead != NULL
                                                  && left_ahead->Status == 1U);
    left_leg_calibration.online_back = (uint8_t)(left_back != NULL
                                                 && left_back->Status == 1U);
    if (left_ahead != NULL && left_back != NULL) {
        left_leg_calibration.raw_ahead_rad = left_ahead->Position;
        left_leg_calibration.raw_back_rad = left_back->Position;
        left_leg_calibration.speed_ahead_rad_s = left_ahead->Speed;
        left_leg_calibration.speed_back_rad_s = left_back->Speed;
    }
    left_leg_calibration.wheel_x_m = 0.0f;
    left_leg_calibration.wheel_y_m = 0.0f;
    left_leg_calibration.length_m = 0.0f;
    left_leg_calibration.theta_rad = 0.0f;
    left_leg_calibration.model_status = RM26_LEG_ERR_UNCONFIGURED;
    if (left_online() && left_leg_calibration.reference_captured) {
        left_leg_calibration.model_status = rm26_leg_solve(&observation_model,
            left_back->Position, left_ahead->Position,
            left_back->Speed, left_ahead->Speed,
            &pose, &d_length, &d_theta);
        if (left_leg_calibration.model_status == RM26_LEG_OK) {
            left_leg_calibration.wheel_x_m = pose.wheel_x;
            left_leg_calibration.wheel_y_m = pose.wheel_y;
            left_leg_calibration.length_m = pose.length;
            left_leg_calibration.theta_rad = pose.theta;
        }
    }
    left_zero_torque();
}
