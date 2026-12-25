#ifndef CHASSIS_RIGHTING_H
#define CHASSIS_RIGHTING_H
#include <stdint.h>

typedef enum {
    RIGHTING_STAGE_IDLE = 0,
    RIGHTING_STAGE_SIDE,
    RIGHTING_STAGE_FLIP,
    RIGHTING_STAGE_TUCK,
    RIGHTING_STAGE_STABILIZE,
    RIGHTING_STAGE_SUPPORT
} righting_stage_t;

typedef struct {
    uint32_t start, last, stable_ms, stalled_ms;
    uint32_t flip_exit_ms, flip_retry_ms, tuck_start;
    uint32_t tuck_quiet_ms, assist_start;
    float tuck_pitch_anchor, assist_center[2];
    uint8_t assist_count, assist_active;
    float ref[4], travel[4];
    float pitch_filt;
    float wheel_mix, rollback_nm;
    uint8_t wheel_engaged, sweeping;
    uint8_t initialized;
    uint8_t stage;
} righting_state_t;

typedef enum { RIGHTING_WORKING, RIGHTING_READY, RIGHTING_TIMEOUT,
               RIGHTING_INVALID, RIGHTING_STALLED } righting_result_t;

/* Zero state starts one attempt. Inputs and outputs use policy axes and order.
 * g is down in FLU, omega is physical body rate, time in milliseconds. */
righting_result_t chassis_righting_step(righting_state_t *s, uint32_t now,
    const float g[3], const float omega[3], const float q[4], const float dq[4],
    const float wheel[2], float torque[6]);
#endif
