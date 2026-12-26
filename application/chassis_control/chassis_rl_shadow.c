#include "chassis_rl_shadow.h"
#include "chassis_rl_controller.h"
#include "chassis_zero_speed.h"
#include "chassis_motor_output.h"
#include "chassis_control.h"
#include "rl_reference_vectors.h"
#include "network.h"
#include "network_data_params.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include <math.h>
#include <string.h>

#define RL_SHADOW_TWO_PI_RAD 6.28318530718f

static uint32_t activation[(AI_NETWORK_DATA_ACTIVATIONS_SIZE + 3U)/4U];
static ai_handle network = AI_HANDLE_NULL;
volatile chassis_rl_shadow_telemetry_t g_chassis_rl_shadow;
static float previous_action[6];
static chassis_rl_action_t latest_action;
static uint32_t action_sequence;
static volatile uint32_t reset_epoch;
typedef enum {
    RL_JUMP_STAGE_IDLE = 0,
    RL_JUMP_STAGE_CROUCH = 1,
    RL_JUMP_STAGE_LAUNCH = 2
} rl_jump_stage_t;

typedef struct {
    rl_jump_stage_t stage;
    float elapsed_s;
    float duration_s;
    float peak_height_m;
} rl_jump_ctrl_t;

static rl_jump_ctrl_t g_rl_jump;
static uint32_t jump_end_tick;
static uint32_t last_jump_count;

void chassis_rl_jump_reset(void)
{
    g_rl_jump.stage = RL_JUMP_STAGE_IDLE;
    g_rl_jump.elapsed_s = 0.0f;
    g_rl_jump.duration_s = 0.0f;
    g_rl_jump.peak_height_m = 0.0f;
}

/* Edge-trigger one R14_3150 ballistic jump (standard 0.56 m, high 0.64 m) with pre-jump crouch. */
void chassis_rl_jump_trigger(float peak_height_m)
{
    if (g_rl_jump.stage != RL_JUMP_STAGE_IDLE) {
        return;
    }
    const float g = 9.81f;
    const float pt = 0.24f;                 /* fixed_tuck_time_s */
    const float push_start_h = 0.21f;
    const float max_rel_h = 0.38f;
    const float exit_scale = 1.35f;
    const float min_dur = 0.36f;

    float h_peak = peak_height_m < 0.42f ? 0.42f : (peak_height_m > 0.72f ? 0.72f : peak_height_m);
    float dh = h_peak > push_start_h ? (h_peak - push_start_h) : 0.0f;
    float disc = (g * pt) * (g * pt) + 8.0f * g * dh;
    float raw_vz = 0.5f * (-g * pt + sqrtf(disc));
    float rel_h = push_start_h + 0.5f * raw_vz * pt;
    if (rel_h > max_rel_h) {
        rel_h = max_rel_h;
    }
    float vz = sqrtf(h_peak > rel_h ? (2.0f * g * (h_peak - rel_h)) : 0.0f);
    float dur = pt + (vz / g) * exit_scale;
    if (dur < min_dur) {
        dur = min_dur;
    }

    g_rl_jump.peak_height_m = h_peak;
    g_rl_jump.duration_s = dur;
    g_rl_jump.elapsed_s = 0.0f;
    g_rl_jump.stage = (RL_JUMP_CROUCH_DURATION_S > 0.0f)
        ? RL_JUMP_STAGE_CROUCH : RL_JUMP_STAGE_LAUNCH;
}

static float clamp(float v, float lo, float hi);

/* Called once per 50 Hz (dt = 0.02 s) cycle in observe() to populate o[3] (during crouch) and obs[28..34]. */
static uint8_t rl_jump_fill_mode_obs(float o[35], float dt_s)
{
    for (unsigned i = 28U; i < 35U; ++i) {
        o[i] = 0.0f;
    }
    if (g_rl_jump.stage == RL_JUMP_STAGE_CROUCH) {
        g_rl_jump.elapsed_s += dt_s;
        if (g_rl_jump.elapsed_s >= RL_JUMP_CROUCH_DURATION_S) {
            g_rl_jump.stage = RL_JUMP_STAGE_LAUNCH;
            g_rl_jump.elapsed_s = 0.0f;
        } else {
            o[3] = 5.0f * clamp(RL_JUMP_CROUCH_HEIGHT_M, 0.0f, 1.0f);
            o[28] = 1.0f;
            return 0U;
        }
    }
    if (g_rl_jump.stage == RL_JUMP_STAGE_LAUNCH) {
        g_rl_jump.elapsed_s += dt_s;
        if (g_rl_jump.elapsed_s >= g_rl_jump.duration_s) {
            chassis_rl_jump_reset();
            o[3] = 5.0f * clamp(RL_DEFAULT_HEIGHT_M, 0.0f, 1.0f);
            o[28] = 1.0f;
            return 1U; /* finished this cycle */
        }
        float phase = g_rl_jump.elapsed_s / g_rl_jump.duration_s;
        if (phase < 0.0f) {
            phase = 0.0f;
        }
        if (phase > 1.0f) {
            phase = 1.0f;
        }
        o[32] = 1.0f;
        o[33] = g_rl_jump.peak_height_m * 5.0f;
        o[34] = phase;
        return 0U;
    }
    o[28] = 1.0f;
    return 0U;
}
static float clamp(float v, float lo, float hi) { if (!isfinite(v)) return NAN; return v < lo ? lo : (v > hi ? hi : v); }
static int run(const float input[35], float output[6])
{
    ai_buffer *in = ai_network_inputs_get(network, NULL);
    ai_buffer *out = ai_network_outputs_get(network, NULL);
    if (!in || !out || !in[0].data || !out[0].data) return 0;
    memcpy(in[0].data, input, 35U * sizeof(float));
    if (ai_network_run(network, in, out) != 1) return 0;
    memcpy(output, out[0].data, 6U * sizeof(float));
    for (unsigned i=0; i<6; ++i) if (!isfinite(output[i])) return 0;
    return 1;
}
static int observe(const chassis_state_snapshot_t *s, float o[35], uint8_t *jump_finished)
{
    memset(o, 0, 35U * sizeof(float));
    o[0]=clamp(s->vx_command,-100,100); o[1]=0;
    o[2]=clamp(s->wz_command,-100,100);
    /* L_set is leg length, not yet validated as the policy height command. */
    o[3]=5.0f*clamp(s->height_command,0,1);
    /* INS_data.wx/wy/wz reverses right-hand body frame signs for LR control.
     * Negate back to match INS_projected_gravity and the policy contract. */
    o[4]=0.5f*clamp(-s->imu.wx,-100,100);
    o[5]=0.5f*clamp(-s->imu.wy,-100,100);
    o[6]=0.5f*clamp(-s->imu.wz,-100,100);
    for (unsigned i=0;i<3;i++) o[7+i]=clamp(s->gravity[i],-100,100);
    for (unsigned i = 0U; i < 4U; i++) {
        uint8_t idx = g_rl_snapshot_joint_idx[i];
        float q_pol = remainderf(g_rl_joint_sign[i] * s->q[idx] + g_rl_joint_offset[i],
                                 RL_SHADOW_TWO_PI_RAD);
        o[10U + i] = clamp(q_pol - RL_REST_ANGLE_RAD, -100.0f, 100.0f);
        o[16U + i] = 0.1f * clamp(g_rl_joint_sign[i] * s->dq[idx], -200.0f, 200.0f);
    }
    for (unsigned i=0;i<2;i++) o[20+i]=0.1f*clamp(g_rl_wheel_sign[i]*s->dq[4+i],-200,200);
    for (unsigned i=0;i<6;i++) o[22+i]=clamp(previous_action[i],-100,100);
    uint8_t finished = rl_jump_fill_mode_obs(o, 0.02f);
    if (jump_finished) {
        *jump_finished = finished;
    }
    for (unsigned i=0;i<35;i++) if (!isfinite(o[i])) return 0;
    return 1;
}
static void shadow_task(void *arg)
{
    (void)arg;
    ai_handle acts[] = { AI_HANDLE_PTR(activation) };
    ai_error err = ai_network_create_and_init(&network, acts, NULL);
    g_chassis_rl_shadow.init_error_type=err.type;
    g_chassis_rl_shadow.init_error_code=err.code;
    if (err.type != AI_ERROR_NONE) { vTaskDelete(NULL); return; }
    g_chassis_rl_shadow.init_ok=1;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; /* Never reset a counter shared with other code. */
    g_chassis_rl_shadow.cpu_hz=SystemCoreClock;
    for (unsigned i=0;i<RL_REFERENCE_COUNT;i++) {
        float out[6];
        if (!run(rl_reference_input[i],out)) { g_chassis_rl_shadow.reference_failed++; continue; }
        for (unsigned j=0;j<6;j++) {
            float d=fabsf(out[j]-rl_reference_output[i][j]);
            if (d>g_chassis_rl_shadow.reference_max_abs_error) g_chassis_rl_shadow.reference_max_abs_error=d;
            if (d>1e-5f+1e-5f*fabsf(rl_reference_output[i][j])) g_chassis_rl_shadow.reference_failed++;
        }
        g_chassis_rl_shadow.reference_cases++;
    }
    g_chassis_rl_shadow.reference_done=1;
    TickType_t wake=xTaskGetTickCount(), last=0;
    zero_speed_t hold = {0};
    uint32_t hold_epoch = 0;
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
        TickType_t now=xTaskGetTickCount();
        if (last) {
            uint32_t delta=(uint32_t)(now-last);
            g_chassis_rl_shadow.period_ticks_last=delta;
            if (!g_chassis_rl_shadow.period_ticks_min || delta<g_chassis_rl_shadow.period_ticks_min) g_chassis_rl_shadow.period_ticks_min=delta;
            if (delta>g_chassis_rl_shadow.period_ticks_max) g_chassis_rl_shadow.period_ticks_max=delta;
            if (delta>pdMS_TO_TICKS(20)) g_chassis_rl_shadow.deadline_misses++;
        }
        last=now;
        uint32_t epoch_before = reset_epoch;
        chassis_state_snapshot_t s; float obs[35], out[6];
        if (!chassis_control_get_state(&s) || s.sequence==g_chassis_rl_shadow.last_state_sequence) {
            g_chassis_rl_shadow.rejected_count++; continue;
        }
        uint32_t jc = chassis_input_rl_jump_count();
        if (s.mode != CHASSIS_RL_CONTROL || chassis_rl_controller_phase() == RL_PHASE_RIGHTING) {
            chassis_rl_jump_reset();
            last_jump_count = jc;
        } else if (jc != last_jump_count) {
            last_jump_count = jc;
            if (g_rl_jump.stage == RL_JUMP_STAGE_IDLE &&
                (jump_end_tick == 0U ||
                 (uint32_t)((uint32_t)now - jump_end_tick) >= pdMS_TO_TICKS(RL_JUMP_COOLDOWN_MS))) {
                chassis_rl_jump_trigger(RL_JUMP_PEAK_M);
            }
        }
        uint8_t jump_finished = 0U;
        if (!observe(&s, obs, &jump_finished)) {
            hold = (zero_speed_t){0};
            g_chassis_rl_shadow.rejected_count++; continue;
        }
        /* Only the inference task owns the integrator. A controller reset
         * invalidates its history even if it occurs between two samples. */
        if (hold_epoch != epoch_before) {
            hold = (zero_speed_t){0};
            hold_epoch = epoch_before;
        }
        int allow_trim = s.local_drive && s.mode == CHASSIS_RL_CONTROL &&
            chassis_rl_controller_phase() == RL_PHASE_ACTIVE &&
            g_rl_jump.stage == RL_JUMP_STAGE_IDLE && !jump_finished &&
            s.wz_command == 0.f && (uint32_t)(now - s.tick) <= CHASSIS_OUTPUT_MAX_AGE_TICKS &&
            s.gravity[2] < -0.975f && fabsf(s.imu.wx) < 1.0f &&
            fabsf(s.imu.wy) < 1.0f && fabsf(s.imu.wz) < 0.50f;
        float trim = chassis_zero_speed_step(&hold, s.tick, allow_trim,
            s.vx_command, s.height_command, WheelRadius * g_rl_wheel_sign[0] * s.dq[4],
            WheelRadius * g_rl_wheel_sign[1] * s.dq[5]);
        obs[0] += trim;
        if (jump_finished) {
            jump_end_tick = (uint32_t)now;
            chassis_input_rl_height_reset();
        }
        uint32_t start=DWT->CYCCNT;
        int ok=run(obs,out);
        uint32_t elapsed=DWT->CYCCNT-start;
        if (!ok) { g_chassis_rl_shadow.rejected_count++; continue; }
        g_chassis_rl_shadow.inference_cycles_last=elapsed;
        if (elapsed>g_chassis_rl_shadow.inference_cycles_max) g_chassis_rl_shadow.inference_cycles_max=elapsed;
        g_chassis_rl_shadow.inference_cycles_sum+=elapsed;
        taskENTER_CRITICAL();
        if (reset_epoch == epoch_before) {
            for (unsigned i=0;i<6;i++) previous_action[i]=clamp(out[i],-100,100);
            memcpy((void*)g_chassis_rl_shadow.observation,obs,sizeof(obs));
            g_chassis_rl_shadow.vx_trim = trim;
            memcpy((void*)g_chassis_rl_shadow.raw_action,out,sizeof(out));
            memcpy((void*)g_chassis_rl_shadow.raw_q,s.q,sizeof(s.q));
            memcpy((void*)g_chassis_rl_shadow.raw_dq,s.dq,sizeof(s.dq));
            memcpy((void*)g_chassis_rl_shadow.gravity,s.gravity,sizeof(s.gravity));
            g_chassis_rl_shadow.last_state_sequence=s.sequence;
            g_chassis_rl_shadow.state_age_ticks=(uint32_t)(now-s.tick);
            g_chassis_rl_shadow.sample_count++;
            latest_action.sequence=++action_sequence;
            latest_action.tick=(uint32_t)now;
            latest_action.obs_tick=s.tick;
            latest_action.start_vx = s.vx_command != 0.f && trim != 0.f ? s.vx_command : 0.f;
            latest_action.init_ok=(uint8_t)g_chassis_rl_shadow.init_ok;
            latest_action.reference_ok=(uint8_t)(g_chassis_rl_shadow.reference_done &&
                                                 g_chassis_rl_shadow.reference_cases==RL_REFERENCE_COUNT &&
                                                 g_chassis_rl_shadow.reference_failed==0U);
            latest_action.valid=1U;
            memcpy(latest_action.raw_action,out,sizeof(out));
        }
        taskEXIT_CRITICAL();
        g_chassis_rl_shadow.stack_high_water_words=(uint32_t)uxTaskGetStackHighWaterMark(NULL);
        g_chassis_rl_shadow.heap_free_bytes=(uint32_t)xPortGetFreeHeapSize();
    }
}
void chassis_rl_shadow_start(void)
{
    BaseType_t ok=xTaskCreate(shadow_task,"rl_shadow",1024,NULL,(UBaseType_t)osPriorityNormal4,NULL);
    g_chassis_rl_shadow.task_created=(ok==pdPASS);
}

uint8_t chassis_rl_shadow_get_action(chassis_rl_action_t *out)
{
    if (!out) return 0U;
    taskENTER_CRITICAL();
    *out = latest_action;
    taskEXIT_CRITICAL();
    return out->valid;
}

void chassis_rl_shadow_reset_history(void)
{
    uint32_t jc = chassis_input_rl_jump_count();
    taskENTER_CRITICAL();
    ++reset_epoch;
    chassis_rl_jump_reset();
    last_jump_count = jc;
    memset(previous_action, 0, sizeof(previous_action));
    latest_action.valid = 0U;
    taskEXIT_CRITICAL();
}

uint8_t chassis_rl_shadow_is_jumping(void)
{
    return (uint8_t)g_rl_jump.stage;
}
