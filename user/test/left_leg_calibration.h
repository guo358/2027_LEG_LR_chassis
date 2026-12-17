#ifndef RM26_LEFT_LEG_CALIBRATION_H
#define RM26_LEFT_LEG_CALIBRATION_H

#include <stdint.h>

typedef struct {
    uint32_t timestamp_ms;
    float raw_ahead_rad;   /* CAN 0x003, model OE/q1 */
    float raw_back_rad;    /* CAN 0x004, model OB/q2 */
    float speed_ahead_rad_s;
    float speed_back_rad_s;
    float reference_ahead_rad;
    float reference_back_rad;
    float offset_ahead_rad;
    float offset_back_rad;
    float wheel_x_m;
    float wheel_y_m;
    float length_m;
    float theta_rad;
    int32_t model_status;
    int8_t direction_ahead;
    int8_t direction_back;
    uint8_t online_ahead;
    uint8_t online_back;
    uint8_t reference_captured;
} left_leg_calibration_t;

extern left_leg_calibration_t left_leg_calibration;

void left_leg_calibration_init(void);
void left_leg_calibration_step(void);
/* Call only while the mechanism is physically at the documented CAD pose.
 * Set the observed encoder directions first; no motor torque is applied. */
uint8_t left_leg_calibration_set_directions(int8_t ahead, int8_t back);
uint8_t left_leg_calibration_capture_reference(void);
void left_leg_calibration_send_init(uint16_t motor_id);
void left_leg_calibration_send_enable(uint16_t motor_id);

#endif
