#include "chassis_rl_shadow.h"
#include "chassis_rl_controller.h"
#include "chassis_control.h"
#include "rl_reference_vectors.h"
#include "network.h"
#include "network_data_params.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

static uint32_t activation[(AI_NETWORK_DATA_ACTIVATIONS_SIZE + 3U)/4U];
static ai_handle network = AI_HANDLE_NULL;
volatile chassis_rl_shadow_telemetry_t g_chassis_rl_shadow;
static float previous_action[6];
static chassis_rl_action_t latest_action;
static uint32_t action_sequence;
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
static int observe(const chassis_state_snapshot_t *s, float o[35])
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
    for (unsigned i=0;i<4;i++) {
        o[10+i]=clamp(g_rl_joint_sign[i]*s->q[i]+g_rl_joint_offset[i]+0.32033f,-100,100);
        o[16+i]=0.1f*clamp(g_rl_joint_sign[i]*s->dq[i],-200,200);
    }
    for (unsigned i=0;i<2;i++) o[20+i]=0.1f*clamp(g_rl_wheel_sign[i]*s->dq[4+i],-200,200);
    for (unsigned i=0;i<6;i++) o[22+i]=clamp(previous_action[i],-100,100);
    o[28]=1;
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
        chassis_state_snapshot_t s; float obs[35], out[6];
        if (!chassis_control_get_state(&s) || s.sequence==g_chassis_rl_shadow.last_state_sequence || !observe(&s,obs)) {
            g_chassis_rl_shadow.rejected_count++; continue;
        }
        uint32_t start=DWT->CYCCNT;
        int ok=run(obs,out);
        uint32_t elapsed=DWT->CYCCNT-start;
        if (!ok) { g_chassis_rl_shadow.rejected_count++; continue; }
        g_chassis_rl_shadow.inference_cycles_last=elapsed;
        if (elapsed>g_chassis_rl_shadow.inference_cycles_max) g_chassis_rl_shadow.inference_cycles_max=elapsed;
        g_chassis_rl_shadow.inference_cycles_sum+=elapsed;
        for (unsigned i=0;i<6;i++) previous_action[i]=clamp(out[i],-100,100);
        taskENTER_CRITICAL();
        memcpy((void*)g_chassis_rl_shadow.observation,obs,sizeof(obs));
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
        latest_action.init_ok=(uint8_t)g_chassis_rl_shadow.init_ok;
        latest_action.reference_ok=(uint8_t)(g_chassis_rl_shadow.reference_done &&
                                             g_chassis_rl_shadow.reference_cases==RL_REFERENCE_COUNT &&
                                             g_chassis_rl_shadow.reference_failed==0U);
        latest_action.valid=1U;
        memcpy(latest_action.raw_action,out,sizeof(out));
        taskEXIT_CRITICAL();
        g_chassis_rl_shadow.stack_high_water_words=(uint32_t)uxTaskGetStackHighWaterMark(NULL);
        g_chassis_rl_shadow.heap_free_bytes=(uint32_t)xPortGetFreeHeapSize();
    }
}
void chassis_rl_shadow_start(void)
{
    BaseType_t ok=xTaskCreate(shadow_task,"rl_shadow",1024,NULL,tskIDLE_PRIORITY+1,NULL);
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
    taskENTER_CRITICAL();
    memset(previous_action, 0, sizeof(previous_action));
    latest_action.valid = 0U;
    taskEXIT_CRITICAL();
}
