#include "chassis_stair.h"
#include "chassis_motor_output.h"
#include "chassis_rl_controller.h"
#include "chassis_rl_shadow.h"
#include "ClimbKNN.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

/* SolidWorks 10mm, axes forward/up. All lengths in metres, angles in radians.
 * Geometry limits apply to the differential stroke, not common hip rotation. */
#define LONG_M      0.320f
#define SHORT_M     0.210f
#define RADIUS_M    0.0635f
#define PITCH_DOWN  0.40142573f
#define BACK_SWING  1.400f
#define HALF_PI_F   1.57079633f
#define TWO_PI_F    6.28318531f
#define APPROACH_H  0.390f   /* R8 base height command, NOT leg length */
#define MAX_TAU_NM  12.0f
#define MAX_RATE_NM_MS 0.40f

volatile stair_diag_t g_stair = {.drive_enabled=CHASSIS_STAIR_DRIVE_ENABLE};
typedef struct {
    stair_stage_t stage;
    uint32_t start, last, stable, armed_since, impact_since;
    uint8_t previous_run, selector, settling, extending, detecting;
    float from_l, from_a, speed, tau[4];
    uint32_t output_ms;
} stair_context_t;
static stair_context_t st;

static float clip(float x,float bound)
{
    return fminf(bound,fmaxf(-bound,x));
}
static void enter(stair_stage_t stage,uint32_t now)
{
    st.stage=stage;
    st.start=now;
    st.settling=0;
    st.from_l=g_stair.length_ref;
    st.from_a=g_stair.angle_ref;
    g_stair.stage=stage;
    g_stair.elapsed_ms=0;
}
static stair_output_t fail(stair_fault_t why)
{
    st.stage=STAIR_FAULT;
    g_stair.stage=STAIR_FAULT;
    g_stair.fault=why;
    return STAIR_INHIBIT;
}
static int stable(int ok,uint32_t now,uint32_t delay)
{
    if (!ok) st.settling=0;
    else if (!st.settling) {st.stable=now; st.settling=1;}
    return st.settling && now-st.stable>=delay;
}
static float ease(uint32_t elapsed,uint32_t duration)
{
    float t=fminf(1.f,(float)elapsed/duration);
    return t*t*t*(10.f+t*(-15.f+6.f*t));
}
static float drop(float p)
{
    /* Lowest plate vertex around the 23 degree support pose. */
    return 0.257741f*sinf(p)+0.079178f*cosf(p);
}
static void reset(chassis_move_t *m)
{
    if (m->chassis_state==CLIMB_THE_STAIRS) m->chassis_state=ZERO_FORCE;
    m->ClimbFlag=0.f;
    m->chassis_climb_stage=FALL_DOWN;
    st=(stair_context_t){0};
    g_stair=(stair_diag_t){.drive_enabled=CHASSIS_STAIR_DRIVE_ENABLE};
    impact_detector_init();
}
static void start_attempt(uint8_t selector,uint32_t now)
{
    st.selector=selector;
    g_stair.step_cm=selector==3U ? 20U : 15U;
    float base=drop(PITCH_DOWN)-RADIUS_M;
    g_stair.lean_angle=acosf((base+0.01f*g_stair.step_cm)/LONG_M);
    g_stair.land_angle=acosf(base/SHORT_M);
    enter(STAIR_APPROACH,now);
}

/* Keep the original four feature definitions paired with their trained centroids.
 * The independent speed/deceleration guards use physical wheel averages. */
static int impact(chassis_move_t *m,const INS_data_t *imu,uint32_t now)
{
    const state_t *s=&m->Leg_State;
    float left=-m->Wheel_Left.chassis_motor_measure->speed_rads*RADIUS_M;
    float right=m->Wheel_Right.chassis_motor_measure->speed_rads*RADIUS_M;
    float speed=0.5f*(left+right);
    g_stair.speed_mps=speed;
    if (!isfinite(s->kf_dx) || !isfinite(s->wheel_dx) || !isfinite(s->wheel_dx_Gap) ||
        !isfinite(speed) || !isfinite(imu->ax)) {
        impact_detector_init();
        st.extending=st.detecting=g_stair.armed=0;
        return 0;
    }
    impact_detector_update(s->kf_dx,s->wheel_dx,s->kf_dx-s->wheel_dx,s->wheel_dx_Gap);
    m->ClimbFlag=impact_get_confidence();
    g_stair.confidence=m->ClimbFlag;
    int extended=fabs(m->Left_Leg.leg_L-LONG_M)<0.010 &&
                 fabs(m->Right_Leg.leg_L-LONG_M)<0.010 &&
                 m->vx_set>=0.2f && fabsf(imu->angle_roll)<0.12f &&
                 fabsf(imu->angle_pitch)<0.18f && fabsf(imu->wz)<0.5f;
    if (!extended) st.extending=0;
    else if (!st.extending) {st.extending=1; st.armed_since=now;}
    g_stair.armed=st.extending && now-st.armed_since>=400U;
    int hit=g_stair.armed && m->ClimbFlag<0.75f && imu->ax < -1.5f &&
            st.speed>0.2f && st.speed<1.2f && fabsf(left-right)<0.6f;
    if (!hit) {
        st.detecting=0;
        st.speed+=0.04f*(speed-st.speed);
    } else if (!st.detecting) {st.impact_since=now; st.detecting=1;}
    return st.detecting && now-st.impact_since>=3U;
}

/* Relative joint effort is only a load proxy, not a measured contact force. */
static float effort(const joint_motor_t *a,const joint_motor_t *b)
{
    return fabsf(a->chassis_motor_measure->Torque-b->chassis_motor_measure->Torque);
}

stair_output_t chassis_stair_prepare(chassis_move_t *m,const TwoBoardControlGimbal_t *cmd,
                                     uint32_t now)
{
    if (chassis_selected_source==CHASSIS_INPUT_OFF || m->chassis_mode==CHASSIS_ZERO_FORCE) {
        if (st.stage!=STAIR_IDLE || st.previous_run) reset(m);
        return STAIR_PASS;
    }
    if (st.stage==STAIR_FAULT) return STAIR_INHIBIT;
    int can=chassis_selected_source==CHASSIS_INPUT_CAN && m->chassis_mode==CHASSIS_RL_CONTROL;
    int active=can && chassis_rl_controller_phase()==RL_PHASE_ACTIVE &&
               !chassis_rl_shadow_is_jumping();
    int request=can && cmd->mode==7U && (cmd->legL_mode==1U || cmd->legL_mode==3U);
    if (st.stage==STAIR_IDLE) {
        int edge=st.previous_run && request && active;
        st.previous_run=active && (cmd->mode==1U || cmd->mode==2U);
        if (!edge) return STAIR_PASS; /* zero-force -> 7 remains righting */
        start_attempt(cmd->legL_mode,now);
        st.last=now;
    }
    if (!request || st.selector!=cmd->legL_mode) {
        if (st.stage>=STAIR_CONTACT && st.stage<=STAIR_RECOVER) return fail(STAIR_CANCEL);
        reset(m);
        st.previous_run=active && (cmd->mode==1U || cmd->mode==2U);
        return STAIR_PASS;
    }
    if (st.stage==STAIR_DONE) {
        if (CHASSIS_STAIR_DRIVE_ENABLE) {
            m->vx_set=m->wz_set=0.f;
            m->L_set=m->Left_Leg.leg_L_set=m->Right_Leg.leg_L_set=RL_DEFAULT_HEIGHT_M;
        }
        return STAIR_PASS;
    }
    uint32_t elapsed=now-st.start,dt=now-st.last;
    st.last=now;
    g_stair.elapsed_ms=elapsed;
    if (st.stage==STAIR_RECOVER) {
        m->vx_set=m->wz_set=0.f;
        m->L_set=RL_DEFAULT_HEIGHT_M;
        if (chassis_rl_controller_phase()==RL_PHASE_TRIP) return fail(STAIR_RL_TRIP);
        if (active) {m->chassis_state=STANDING; enter(STAIR_DONE,now);}
        return STAIR_PASS;
    }
    INS_data_t imu;
    Leg_state_t *l=&m->Left_Leg,*r=&m->Right_Leg;
    if (!active || !chassis_motors_ready() || !INS_balance_read(&imu) ||
        !isfinite(imu.angle_pitch) || !isfinite(imu.angle_roll) || !isfinite(imu.wy) ||
        !isfinite(imu.ax) || !isfinite(imu.az) || !l->model_valid || !r->model_valid) {
        if (st.stage==STAIR_APPROACH) {reset(m);return STAIR_PASS;}
        return fail(STAIR_FEEDBACK);
    }
    float p=-imu.angle_pitch;
    float al=remainderf(p+(float)l->leg_phi0+HALF_PI_F,TWO_PI_F);
    float ar=remainderf(p-(float)r->leg_phi0-HALF_PI_F,TWO_PI_F);
    float a=0.5f*(al+ar),len=0.5f*(l->leg_L+r->leg_L);
    g_stair.pitch_down=p;
    g_stair.left_angle=al;
    g_stair.right_angle=ar;
    if (st.stage==STAIR_APPROACH) {
        if (CHASSIS_STAIR_DRIVE_ENABLE) {
            m->L_set=l->leg_L_set=r->leg_L_set=APPROACH_H;
            m->vx_set=clip(m->vx_set,1.0f);
            m->wz_set=0.f;
        }
        if (elapsed>5000U || dt>10U || l->leg_L>0.332 || r->leg_L>0.332) {
            g_stair.fault=dt>10U ? STAIR_TIMING : elapsed>5000U ? STAIR_TIMEOUT : STAIR_LIMIT;
            if (CHASSIS_STAIR_DRIVE_ENABLE) {
                m->vx_set=m->wz_set=0.f;
                m->L_set=l->leg_L_set=r->leg_L_set=RL_DEFAULT_HEIGHT_M;
            }
            enter(STAIR_DONE,now);
            return STAIR_PASS;
        }
        if (!impact(m,&imu,now)) return STAIR_PASS;
        g_stair.contact=1;
        if (!CHASSIS_STAIR_DRIVE_ENABLE) return STAIR_PASS;
        /* Do not take over from a controller that has not completed its ramp
         * or from a stale/failed previous CAN output. */
        chassis_output_snapshot_t last;
        if (g_chassis_rl_ctrl.ramp_scale<1.f ||
            chassis_last_sent(&last)!=CHASSIS_OUTPUT_OK ||
            last.owner!=CHASSIS_OWNER_RL || last.source!=CHASSIS_INPUT_CAN ||
            (uint32_t)(xTaskGetTickCount()-last.tick)>CHASSIS_OUTPUT_MAX_AGE_TICKS)
            return STAIR_PASS;
        st.tau[0]=clip(last.joint[3],MAX_TAU_NM);
        st.tau[1]=clip(last.joint[2],MAX_TAU_NM);
        st.tau[2]=clip(last.joint[1],MAX_TAU_NM);
        st.tau[3]=clip(last.joint[0],MAX_TAU_NM);
        g_stair.length_ref=len;
        g_stair.angle_ref=a;
        enter(STAIR_CONTACT,now);
        elapsed=dt=0;
        st.output_ms=now;
    }
    m->vx_set=m->wz_set=0.f;
    m->chassis_state=CLIMB_THE_STAIRS;
    m->chassis_climb_stage=st.stage<STAIR_SWING ? FALL_DOWN :
                           st.stage==STAIR_SWING ? LEGS_TURN : LEGS_SHORT;
    if (dt>10U) return fail(STAIR_TIMING);
    if (fabsf(imu.angle_roll)>0.22f || p< -0.2f || p>0.60f ||
        fabsf(al-ar)>0.16f || fabs(l->leg_L-r->leg_L)>0.025 ||
        l->leg_L<0.15 || l->leg_L>0.332 || r->leg_L<0.15 || r->leg_L>0.332)
        return fail(STAIR_LIMIT);
    /* Dead reckoning from the wheel/face impact. Do not integrate spinning wheels. */
    float dt_s=dt*0.001f;
    float ax=imu.ax*cosf(p)+imu.az*sinf(p);
    g_stair.forward_m+=(st.speed+0.5f*ax*dt_s)*dt_s;
    st.speed+=ax*dt_s;
    /* The rear-most / lowest wheel is the limiting one, not the mean. */
    g_stair.wheel_x_m=g_stair.forward_m-RADIUS_M-
        fmaxf(l->leg_L*sinf(al),r->leg_L*sinf(ar));
    float left_gap=drop(p)-l->leg_L*cosf(al)-RADIUS_M;
    float right_gap=drop(p)-r->leg_L*cosf(ar)-RADIUS_M;
    g_stair.wheel_clearance_m=fminf(left_gap,right_gap);
    g_stair.left_load=effort(&m->Joint_Left_Ahead,&m->Joint_Left_Back);
    g_stair.right_load=effort(&m->Joint_Right_Ahead,&m->Joint_Right_Back);
    if (!isfinite(g_stair.forward_m) || !isfinite(g_stair.left_load) ||
        !isfinite(g_stair.right_load)) return fail(STAIR_FEEDBACK);
    if (g_stair.forward_m < -0.05f || g_stair.forward_m > 0.46f ||
        (st.stage==STAIR_SWING && g_stair.wheel_x_m > -RADIUS_M+0.02f &&
         g_stair.wheel_clearance_m<0.f))
        return fail(STAIR_TRACKING);

    float goal_a=g_stair.lean_angle,goal_l=LONG_M;
    uint32_t duration=240U;
    switch (st.stage) {
    case STAIR_CONTACT: break;
    case STAIR_SUPPORT: duration=0; break;
    case STAIR_SWING: goal_a=BACK_SWING; duration=360U; break;
    case STAIR_RETRACT: goal_a=BACK_SWING;goal_l=SHORT_M;duration=260U;break;
    case STAIR_LAND: goal_a=g_stair.land_angle;goal_l=SHORT_M;duration=220U;break;
    default: return fail(STAIR_CANCEL);
    }
    float u=duration ? ease(elapsed,duration) : 1.f;
    g_stair.length_ref=st.from_l+(goal_l-st.from_l)*u;
    g_stair.angle_ref=st.from_a+(goal_a-st.from_a)*u;
    if (elapsed>duration+450U) return fail(STAIR_TIMEOUT);
    if (fabsf(a-g_stair.angle_ref)>0.35f || fabsf(len-g_stair.length_ref)>0.05f)
        return fail(STAIR_TRACKING);
    int reached=elapsed>=duration && fabsf(al-goal_a)<0.07f && fabsf(ar-goal_a)<0.07f &&
                fabs(l->leg_L-goal_l)<0.012 && fabs(r->leg_L-goal_l)<0.012;
    int supported=fabsf(p-PITCH_DOWN)<0.075f && fabsf(imu.wy)<0.8f;
    if (st.stage>=STAIR_SWING && fabsf(p-PITCH_DOWN)>0.14f) return fail(STAIR_TRACKING);
    switch (st.stage) {
    case STAIR_CONTACT:
        if (reached) enter(STAIR_SUPPORT,now);
        break;
    case STAIR_SUPPORT:
        /* While wheels are still on the lower plane, compare plate and step height. */
        g_stair.support=stable(reached && supported &&
            fabsf(RADIUS_M+len*cosf(a)-drop(p)-g_stair.step_cm*0.01f)<0.018f,now,35U);
        if (g_stair.support) enter(STAIR_SWING,now);
        break;
    case STAIR_SWING:
        if (stable(reached && supported && g_stair.wheel_clearance_m>0.025f &&
                   g_stair.forward_m>0.29f,now,15U)) enter(STAIR_RETRACT,now);
        break;
    case STAIR_RETRACT:
        if (stable(reached && supported && g_stair.wheel_x_m>0.015f &&
                   g_stair.wheel_clearance_m>0.025f,now,15U)) enter(STAIR_LAND,now);
        break;
    case STAIR_LAND:
        g_stair.landed=stable(reached && supported && g_stair.wheel_x_m>0.04f &&
            fabsf(left_gap)<0.014f && fabsf(right_gap)<0.014f &&
            g_stair.left_load>1.f && g_stair.right_load>1.f &&
            fabs(l->leg_d_L)<0.12 && fabs(r->leg_d_L)<0.12,now,40U);
        if (g_stair.landed) {
            enter(STAIR_RECOVER,now);
            chassis_rl_request_righting();
            return STAIR_PASS;
        }
        break;
    default: break;
    }
    return STAIR_POSITION;
}

/* Outputs are cleared by caller. No partial writes if either side fails. */
void chassis_stair_apply(chassis_move_t *m)
{
    Leg_state_t *legs[2]={&m->Left_Leg,&m->Right_Leg};
    joint_motor_t *motors[4]={&m->Joint_Left_Back,&m->Joint_Left_Ahead,
                              &m->Joint_Right_Ahead,&m->Joint_Right_Back};
    float target[4],next[4];
    if (!CHASSIS_STAIR_DRIVE_ENABLE || st.stage<STAIR_CONTACT || st.stage>STAIR_LAND) return;
    for (unsigned i=0;i<2;i++) {
        Leg_state_t *leg=legs[i];
        float sign=i ? 1.f : -1.f;
        leg->leg_phi0_set=-HALF_PI_F+sign*(g_stair.pitch_down-g_stair.angle_ref);
        leg->leg_L_set=g_stair.length_ref;
        leg->inverse_status=rm26_leg_inverse(&leg->model,leg->leg_L_set,leg->leg_phi0_set,
            i ? leg->hip_q2 : leg->hip_q1,i ? leg->hip_q1 : leg->hip_q2,
            target+2*i,target+2*i+1);
        leg->inverse_valid=leg->inverse_status==RM26_LEG_OK;
        if (!leg->inverse_valid) {fail(STAIR_INVERSE);return;}
        leg->hip_q1_set=target[i ? 3 : 0];
        leg->hip_q2_set=target[i ? 2 : 1];
    }
    float slew=(st.last-st.output_ms)*MAX_RATE_NM_MS;
    st.output_ms=st.last;
    for (unsigned i=0;i<4;i++) {
        const Joint_Motor_t *fb=motors[i]->chassis_motor_measure;
        float e=remainderf(target[i]-fb->Position,TWO_PI_F);
        if (!isfinite(e) || !isfinite(fb->Speed) || fabsf(e)>0.55f ||
            fabsf(fb->Speed)>25.f || fb->Status!=1U) {fail(STAIR_TRACKING);return;}
        /* Same raw encoder/torque convention as RL (both policy signs cancel). */
        float cmd=clip(40.f*e-1.4f*fb->Speed,MAX_TAU_NM);
        next[i]=st.tau[i]+clip(cmd-st.tau[i],slew);
    }
    for (unsigned i=0;i<4;i++) motors[i]->set_Tp=st.tau[i]=next[i];
    chassis_control_set_owner(CHASSIS_OWNER_POSITION);
}
