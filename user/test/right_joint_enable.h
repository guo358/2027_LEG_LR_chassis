#ifndef RIGHT_JOINT_ENABLE_H
#define RIGHT_JOINT_ENABLE_H

#include <stdint.h>

/*
 * 右腿关节自动恢复：
 *   状态0x00 -> 发送初始化命令 0xFC
 *   状态0x0D -> 发送重新使能命令 0xFB
 * 仅操作CAN2上的0x001和0x002，不向左侧0x003/0x004发送任何报文。
 */
void RightJoint_AutoRecover(uint8_t right_back_status, uint8_t right_ahead_status);

/* 单腿测试启动阶段使用的底层恢复命令。仅允许右腿 0x001/0x002。 */
void RightJoint_SendInit(uint16_t motor_id);
void RightJoint_SendEnable(uint16_t motor_id);

#endif
