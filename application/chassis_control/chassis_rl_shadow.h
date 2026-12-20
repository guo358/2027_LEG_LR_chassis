#ifndef CHASSIS_RL_SHADOW_H
#define CHASSIS_RL_SHADOW_H
#include <stdint.h>
/* Read using a debugger. RL has no path to chassis motor commands. */
typedef struct {
    uint32_t task_created, init_ok, init_error_type, init_error_code;
    uint32_t reference_done, reference_failed, reference_cases;
    float reference_max_abs_error;
    uint32_t sample_count, rejected_count, last_state_sequence, state_age_ticks;
    uint32_t inference_cycles_last, inference_cycles_max;
    uint64_t inference_cycles_sum;
    uint32_t period_ticks_last, period_ticks_min, period_ticks_max, deadline_misses;
    uint32_t stack_high_water_words, heap_free_bytes, cpu_hz;
    uint32_t calibration_confirmed; /* Always 0 until calibrated and revalidated. */
    float observation[35], raw_action[6];
    float raw_q[4], raw_dq[6], gravity[3];
} chassis_rl_shadow_telemetry_t;
extern volatile chassis_rl_shadow_telemetry_t g_chassis_rl_shadow;
void chassis_rl_shadow_start(void);
#endif
