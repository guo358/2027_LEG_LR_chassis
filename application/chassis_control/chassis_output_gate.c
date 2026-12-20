#include "chassis_motor_output.h"
#include <math.h>
#include <string.h>
chassis_output_status_t chassis_output_gate(const chassis_output_snapshot_t *in, uint32_t now, uint8_t devices_offline, uint8_t remote_offline, chassis_output_snapshot_t *out)
{
    if (!out) return CHASSIS_OUTPUT_UNAVAILABLE;
    memset(out, 0, sizeof(*out));
    if (!in || !in->sequence) return CHASSIS_OUTPUT_UNAVAILABLE;
    if ((uint32_t)(now - in->tick) > CHASSIS_OUTPUT_MAX_AGE_TICKS) return CHASSIS_OUTPUT_STALE;
    if (devices_offline || remote_offline) return CHASSIS_OUTPUT_OFFLINE;
    if (in->mode == CHASSIS_ZERO_FORCE) return CHASSIS_OUTPUT_DISABLED;
    for (unsigned i=0;i<4;i++) if (!isfinite(in->joint[i])) return CHASSIS_OUTPUT_NONFINITE;
    *out = *in;
    if (in->mode == CHASSIS_SELF_SAVING) { out->wheel_left=0; out->wheel_right=0; }
    return CHASSIS_OUTPUT_OK;
}
