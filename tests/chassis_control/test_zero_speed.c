#include "chassis_zero_speed.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint32_t now = UINT32_MAX - 400;
static zero_speed_t hold;

static float sample(float command, float speed)
{
    now += 20;
    return chassis_zero_speed_step(&hold,now,1,command,.20f,speed,speed);
}

int main(void)
{
    for (int dir=-1; dir<=1; dir+=2) {
        hold=(zero_speed_t){0};
        float v=dir*.03f, prev=0;
        /* Simple lagged plant with a constant bias, not the RL model. */
        for (int i=0;i<500;i++) {
            float trim=sample(0,v);
            assert(fabsf(trim)<=.12f && fabsf(trim-prev)<.00201f);
            if (i<45) assert(trim==0.f);
            v+=.08f*(trim+dir*.03f-v);
            prev=trim;
        }
        assert(fabsf(v)<.005f);
        assert(sample(.5f*dir,0)==0 && hold.integral==0);
        for (int i=0;i<150;i++) assert(sample(0,0)==0);
        float peak=0;
        assert(sample(.01f*dir,0)==0);
        for (int i=0;i<100;i++) {
            float pulse=dir*sample(.06f*dir,0);
            if (i<6 || i>=15) assert(pulse==0);
            peak=fmaxf(peak,pulse);
        }
        assert(fabsf(peak-.035f)<1e-6f);
        for (int i=0;i<30;i++) assert(sample(0,0)==0);
        for (int i=0;i<10;i++) sample(.06f*dir,0);
        assert(sample(.06f*dir,.02f*dir)==0);
        assert(sample(.06f*dir,0)==0);
    }
    for (int dir=-1; dir<=1; dir+=2) {
        hold=(zero_speed_t){0};
        for (int i=0;i<60;i++) sample(0,-dir*.20f);
        assert(hold.integral==0.f); /* still slew limited */
        for (int i=0;i<250;i++) sample(0,-dir*.20f);
        assert(fabsf(dir*hold.trim-.12f)<1e-6f);
        /* The proportional term consumes .06 m/s of the available .12. */
        assert(fabsf(dir*hold.integral-.06f)<1e-5f);
        float frozen=hold.integral;
        for (int i=0;i<100;i++) sample(0,-dir*.20f);
        assert(fabsf(hold.integral-frozen)<1e-6f);
        for (int i=0;i<100;i++) sample(0,dir*.10f);
        assert(dir*hold.integral<0.f && dir*hold.trim<0.f);
    }
    assert(chassis_zero_speed_step(&hold,now+20,0,0,.2f,0,0)==0);
    assert(!hold.initialized && hold.integral==0);
    for(int i=0;i<150;i++) sample(0,-.03f);
    assert(hold.trim>0);
    now+=60;
    assert(sample(0,-.03f)==0 && hold.trim==0);
    assert(sample(0,NAN)==0 && !hold.initialized);
    assert(chassis_zero_speed_step(&hold,now+20,1,0,.2f,.1f,-.1f)==0);
    assert(!hold.initialized);
    puts("PASS: bias rejection, bounded breakaway, cancel, reset, timing and feedback guards");
}
