#include "right_joint_enable.h"

#include "main.h"
#include "fdcan.h"

static void right_joint_send_control(uint32_t identifier, uint8_t command)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU,
                       0xFFU, 0xFFU, 0xFFU, 0xFFU};

    header.Identifier = identifier;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = 8U;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;
    data[7] = command;

    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &header, data);
}

void RightJoint_SendInit(uint16_t motor_id)
{
    if (motor_id == 0x001U || motor_id == 0x002U)
    {
        right_joint_send_control(motor_id, 0xFCU);
    }
}

void RightJoint_SendEnable(uint16_t motor_id)
{
    if (motor_id == 0x001U || motor_id == 0x002U)
    {
        right_joint_send_control(motor_id, 0xFBU);
    }
}

void RightJoint_AutoRecover(uint8_t right_back_status,
                            uint8_t right_ahead_status)
{
    if (right_back_status == 0x00U || right_ahead_status == 0x00U)
    {
        right_joint_send_control(0x001U, 0xFCU);
        HAL_Delay(20U);
        right_joint_send_control(0x002U, 0xFCU);
    }
    else if (right_back_status == 0x0DU || right_ahead_status == 0x0DU)
    {
        right_joint_send_control(0x001U, 0xFBU);
        HAL_Delay(20U);
        right_joint_send_control(0x002U, 0xFBU);
    }
}
