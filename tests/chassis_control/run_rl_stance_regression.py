"""Check the RL recovery reference, geometric extension and policy handoff."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
ctrl = root / "application/chassis_control"
model = root / "algorithm"
from rl_host import prepare
with tempfile.TemporaryDirectory() as tmp:
    d = Path(tmp)
    (d/"check.c").write_text(prepare(d)+r"""
#include "chassis_zero_speed.h"
int main(void) {
    Measure m[6]={0};
    chassis_move_t c={{m},{m+1},{m+2},{m+3},{m+4},{m+5}};
    chassis_rl_controller_reset();
    float prev[4]={-.98f,-.98f,-.98f,-.98f};
    for(tick=0;tick<1200;tick++) {
        for(int i=0;i<4;i++)
            m[i].Position=(prev[i]-g_rl_joint_offset[i])*g_rl_joint_sign[i];
        chassis_rl_controller_step(&c);
        if(chassis_rl_controller_phase()==RL_PHASE_ACTIVE) break;
        assert(chassis_rl_controller_phase()==RL_PHASE_RECOVER);
        assert(!c.Wheel_Left.set_current && !c.Wheel_Right.set_current);
        for(int i=0;i<4;i++){
            float ref=g_chassis_rl_ctrl.q_target[i];
            assert(fabsf(ref-prev[i])<=0.001501f);
            prev[i]=ref;
        }
    }
    assert(tick>=600 && tick<1200);
    for(int i=0;i<4;i++)
        assert(fabsf(g_chassis_rl_ctrl.q_target[i]+.32033f)<1e-5f);
    for(int i=0;i<2;i++){
        const rm26_leg_side_parameters_t *s=i?&g_rm26_leg_robot_parameters.right:
                                              &g_rm26_leg_robot_parameters.left;
        rm26_leg_model_t model;
        rm26_leg_pose_t p;
        float dl,dt;
        assert(rm26_leg_model_init(&model,&s->linkage,&s->input[0],&s->input[1])==RM26_LEG_OK);
        assert(rm26_leg_solve(&model,m[2*i+1].Position,m[2*i].Position,0,0,&p,&dl,&dt)==RM26_LEG_OK);
        assert(fabsf(p.length+.065f-RL_DEFAULT_HEIGHT_M)<.002f);
    }
    c.Left_Leg.model_valid=c.Right_Leg.model_valid=1;
    assert(g_chassis_rl_ctrl.ramp_scale==0.0f);
    c.Right_Leg.leg_L=.235f;
    sample=(INS_data_t){.angle_pitch=.25f,.angle_roll=-.26f,.wx=1.4f,.wy=-2.67f,.wz=-9.1f};
    c.Left_Leg.leg_L=.16f;
    m[4].speed_rads=-25;
    assert(chassis_rl_spin_command(&c,1)==8.0f);
    for(unsigned t=0;t<600;t++){ ++tick; assert(chassis_rl_spin_command(&c,1)==8.0f); }
    assert(chassis_rl_spin_command(&c,-1)==0.0f);
    sample.wz=-1.1f;
    assert(chassis_rl_spin_command(&c,-1)==0.0f);
    sample.wz=-.9f;
    assert(chassis_rl_spin_command(&c,-1)==-8.0f);
    sample.wz=8.0f;
    assert(chassis_rl_spin_command(&c,-1)==-8.0f);
    assert(chassis_rl_spin_command(&c,1)==0.0f);
    sample.wz=0;
    assert(chassis_rl_spin_command(&c,1)==8.0f);
    sample.wy=NAN;
    assert(chassis_rl_spin_command(&c,1)==0);
    sample=(INS_data_t){0};
    c.Left_Leg.leg_L=.235f;
    m[4].speed_rads=m[5].speed_rads=0;
    assert(chassis_rl_spin_command(&c,1)==8.0f);
    c.Left_Leg.model_valid=0;
    assert(chassis_rl_spin_command(&c,1)==0);
    c.Left_Leg.model_valid=1;
    chassis_rl_controller_reset();
    assert(chassis_rl_spin_command(&c,1)==0);

    for(int i=0;i<4;i++) m[i].Position=(-.32f-g_rl_joint_offset[i])*g_rl_joint_sign[i];
    const float fallen[][3]={{0,0,1},{0,1,0},{0,-1,0},{1,0,0},{-1,0,0}};
    for(int i=0;i<5;i++){
        memcpy(INS_projected_gravity,fallen[i],sizeof(fallen[i]));
        chassis_rl_request_righting();
        for(tick=0;tick<1500;tick++){
            chassis_rl_controller_step(&c);
            assert(phase!=RL_PHASE_ACTIVE);
        }
        assert(phase==RL_PHASE_TRIP);
    }
    INS_projected_gravity[0]=0; INS_projected_gravity[2]=-1;
    /* A 13 degree roll, 0.7 rad/s and 14 rad/s wheels exceeded the old gate.
       Exceeding any new threshold must restart the entire hold interval. */
    righting_state_t gate={0};
    float g[]={0,.224951f,-.974370f}, omega[]={.7f,0,0};
    float q[]={-.32f,-.32f,-.32f,-.32f}, dq[]={1.2f,0,0,0};
    float wheels[]={14,-14}, out[6];
    for(unsigned t=0;t<=200;t++){
        g[1]=t==50?.30f:.224951f;
        g[2]=-sqrtf(1.f-g[1]*g[1]);
        omega[0]=t==60?1.f:.7f;
        wheels[0]=t==70?17.f:14.f;
        dq[0]=t==80?1.7f:1.2f;
        righting_result_t result=chassis_righting_step(&gate,t,g,omega,q,dq,wheels,out);
        if(t==50 || t==60 || t==70 || t==80) assert(gate.stable_ms==0);
        assert(result==(t<160?RIGHTING_WORKING:RIGHTING_READY));
    }
    for(int mode=0;mode<7;mode++){
        chassis_rl_request_righting();
        age=mode==1?80:0;
        online=mode!=2;
        imu_ok_mock=mode!=3;
        INS_projected_gravity[2]=mode==4?NAN:-1;
        for(unsigned t=0;t<300;t++){
            tick=0xfffffff0U+t;
            if(mode==5 && t==170) INS_projected_gravity[2]=1;
            if(mode==6 && t==20) tick+=12;
            chassis_rl_controller_step(&c);
            if(mode==0) assert(phase==(t<201?RL_PHASE_RIGHTING:RL_PHASE_ACTIVE));
        }
        assert(phase==(mode==0?RL_PHASE_ACTIVE:RL_PHASE_TRIP));
        const unsigned faults[]={0,4,1,2,9,11,8};
        assert(g_chassis_rl_ctrl.fault_code==faults[mode]);
    }

    /* New check 1: Folded-leg belly startup enters TUCK with pure wheel braking (no pitch surge). */
    {
        righting_state_t belly={0};
        float gb[]={0.1f,0.0f,-sqrtf(1.0f-0.01f)}, ob[]={0.0f,0.0f,0.0f};
        float qb[]={-0.95f,-0.15f,-0.95f,-0.15f}, dqb[]={0.0f,0.0f,0.0f,0.0f};
        float wb0[]={0.0f,0.0f}, wb1[]={10.0f,-10.0f}, outb[6];
        assert(chassis_righting_step(&belly,0,gb,ob,qb,dqb,wb0,outb)==RIGHTING_WORKING);
        assert(chassis_righting_step(&belly,10,gb,ob,qb,dqb,wb0,outb)==RIGHTING_WORKING);
        assert(belly.stage==RIGHTING_STAGE_TUCK);
        assert(outb[4]==0.0f && outb[5]==0.0f);
        assert(chassis_righting_step(&belly,20,gb,ob,qb,dqb,wb1,outb)==RIGHTING_WORKING);
        assert(outb[4]<0.0f && outb[5]>0.0f);
    }

    /* New check 2: Side-fall pushes ground-side leg asymmetrically and keeps wheels off. */
    {
        float qs[]={-0.32f,-0.32f,-0.32f,-0.32f}, dqs[]={0.0f,0.0f,0.0f,0.0f}, os[]={0.0f,0.0f,0.0f}, ws[]={0.0f,0.0f}, outs[6];
        righting_state_t sl={0}, sr={0};
        float gl[]={0.0f,1.0f,0.0f}, gr[]={0.0f,-1.0f,0.0f};
        for(unsigned t=0;t<=20;t+=10){
            assert(chassis_righting_step(&sl,t,gl,os,qs,dqs,ws,outs)==RIGHTING_WORKING);
            assert(outs[4]==0.0f && outs[5]==0.0f);
            assert(chassis_righting_step(&sr,t,gr,os,qs,dqs,ws,outs)==RIGHTING_WORKING);
            assert(outs[4]==0.0f && outs[5]==0.0f);
        }
        assert(sl.stage==RIGHTING_STAGE_SIDE && sr.stage==RIGHTING_STAGE_SIDE);
        assert(sl.ref[0]>sl.ref[1] && sl.ref[2]<sl.ref[3]);
        assert(sr.ref[2]>sr.ref[3] && sr.ref[0]<sr.ref[1]);
    }

    /* New check 3: During blending, moving legs away from righting.ref must not trip STALLED. */
    {
        INS_projected_gravity[0]=0.0f; INS_projected_gravity[1]=0.0f; INS_projected_gravity[2]=-1.0f;
        age=0; online=1; imu_ok_mock=1;
        sample=(INS_data_t){0};
        for(int i=0;i<4;i++) m[i].Position=(-0.32f-g_rl_joint_offset[i])*g_rl_joint_sign[i];
        chassis_rl_request_righting();
        int moved_in_blend=0;
        for(unsigned t=0;t<220;t++){
            tick=t;
            if(blending){
                /* +0.95 rad is within safe RL range (1.50) but >1.2 rad away from -0.32. */
                for(int i=0;i<4;i++) m[i].Position=(0.95f-g_rl_joint_offset[i])*g_rl_joint_sign[i];
                moved_in_blend=1;
            }
            chassis_rl_controller_step(&c);
            assert(phase==(t<201?RL_PHASE_RIGHTING:RL_PHASE_ACTIVE));
        }
        assert(moved_in_blend && g_chassis_rl_ctrl.fault_code==RL_FAULT_NONE);
    }
    for (int dir=-1;dir<=1;dir+=2) {
        float wheels[2]={0}, pd[2]={dir*.1f,dir*.3f};
        chassis_rl_action_t a={.start_vx=dir*.25f,.obs_tick=tick};
        c.vx_set=a.start_vx;
        c.wz_set=0;
        assert(fabsf(breakaway_nm(&c,&a,tick,wheels,pd)-dir*.02f)<1e-6f);
        pd[0]=dir*.5f; pd[1]=dir*.5f;
        assert(fabsf(breakaway_nm(&c,&a,tick,wheels,pd)-dir*.08f)<1e-6f);
        assert(!breakaway_nm(&c,&a,tick+26,wheels,pd));
        pd[1]=-pd[1];
        assert(!breakaway_nm(&c,&a,tick,wheels,pd));
        pd[1]=-pd[1];
        wheels[1]=.8f;
        assert(!breakaway_nm(&c,&a,tick,wheels,pd));
        wheels[1]=0;
        c.vx_set=0;
        assert(!breakaway_nm(&c,&a,tick,wheels,pd));
        c.vx_set=a.start_vx;
        phase=RL_PHASE_RIGHTING;
        assert(!breakaway_nm(&c,&a,tick,wheels,pd));
        phase=RL_PHASE_ACTIVE;
        chassis_selected_source=CHASSIS_INPUT_RL_SPIN;
        assert(!breakaway_nm(&c,&a,tick,wheels,pd));
        chassis_selected_source=CHASSIS_INPUT_LOCAL;
    }

    /* Zero-speed bias retention across driving/transients, height-change reset, and 0.25 m/s breakaway. */
    {
        zero_speed_t zs={0};
        unsigned zt=0;
        float tr=0.f;
        /* Learn positive trim for backward drift (-0.10 m/s) at 0.37 m. */
        for(int k=0;k<80;k++){ zt+=20; tr=chassis_zero_speed_step(&zs,zt,1,0.f,0.37f,-0.10f,-0.10f); }
        assert(tr>0.05f && zs.integral>0.05f);
        float learned=zs.integral;
        /* Drive forward at 0.8 m/s and brake spike: trim outputs 0 but integral is preserved. */
        for(int k=0;k<10;k++){ zt+=20; assert(chassis_zero_speed_step(&zs,zt,1,0.8f,0.37f,0.6f,0.6f)==0.f); }
        assert(fabsf(zs.integral-learned)<1e-6f);
        /* Release stick at zero speed: after 320 ms settle+center, trim ramps back up immediately. */
        for(int k=0;k<30;k++){ zt+=20; tr=chassis_zero_speed_step(&zs,zt,1,0.f,0.37f,0.f,0.f); }
        assert(tr>0.04f);
        /* Low-speed start (0.25 m/s) with 0.03 m/s micro-sway triggers START_BOOST after 60 ms. */
        float peak_boost=0.f;
        for(int k=0;k<10;k++){
            zt+=20;
            float b=chassis_zero_speed_step(&zs,zt,1,0.25f,0.37f,0.03f,0.03f);
            if(b>peak_boost) peak_boost=b;
        }
        assert(peak_boost>0.03f && fabsf(zs.integral-learned)<1e-6f);
        /* Changing height by >25 mm (0.37 -> 0.30) resets integral. */
        zt+=20;
        assert(chassis_zero_speed_step(&zs,zt,1,0.f,0.30f,0.f,0.f)==0.f && zs.integral==0.f);
    }

    /* Wheel static friction feedforward: deadband, sign(w_des), and Amp->Nm conversion. */
    {
        float expected_nm = RL_WHEEL_STATIC_CURRENT_A * RL_WHEEL_STATIC_FF_RATIO *
                            (16384.0f / 20.0f) * LR_WHEEL_NM_PER_COUNT;
        assert(wheel_static_friction_ff_nm(0.0f) == 0.0f);
        assert(wheel_static_friction_ff_nm(RL_WHEEL_STATIC_DEADBAND_RADS) == 0.0f);
        assert(wheel_static_friction_ff_nm(-RL_WHEEL_STATIC_DEADBAND_RADS) == 0.0f);
        assert(wheel_static_friction_ff_nm(NAN) == 0.0f);
        assert(fabsf(wheel_static_friction_ff_nm(0.20f) - expected_nm) < 1e-6f);
        assert(fabsf(wheel_static_friction_ff_nm(-0.20f) + expected_nm) < 1e-6f);
        assert(fabsf(expected_nm * LR_WHEEL_CURRENT_PER_NM -
                     (RL_WHEEL_STATIC_CURRENT_A * RL_WHEEL_STATIC_FF_RATIO * 16384.0f / 20.0f)) < 1e-3f);
    }
}
""")
    exe = d/"check.exe"
    subprocess.run(["gcc","-std=c11","-I",d,"-I",ctrl,"-I",model,d/"check.c",
                    ctrl/"chassis_righting.c",ctrl/"chassis_zero_speed.c",model/"rm26_leg_model.c",model/"rm26_leg_parameters.c","-lm","-o",exe],check=True)
    subprocess.run([exe],check=True)
    print("PASS: RL recovery slew, zero wheels, 235 mm legs, policy zero, immediate 8 rad/s command during torque ramp, continuous spin, reversal, invalid feedback reset, righting, frozen falls, stale actions, offline, IMU, unstable blend and tick wrap")
