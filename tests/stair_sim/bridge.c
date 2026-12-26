#include "rm26_leg_parameters.h"
#include <math.h>
/* Both encoders in OE, OB order. Return FK and the actual linkage nodes in mm. */
__declspec(dllexport) int sample(int right, double L, double angle, double *v) {
    const rm26_leg_side_parameters_t *p = right ? &g_rm26_leg_robot_parameters.right : &g_rm26_leg_robot_parameters.left;
    const rm26_leg_geometry_t *g = &p->linkage;
    rm26_leg_model_t m;
    rm26_leg_pose_t f;
    float a,b,dl,dt;
    int rc=rm26_leg_model_init(&m,g,p->input,p->input+1);
    if(rc) return rc;
    rc=rm26_leg_inverse(&m,L/1000.,angle,v[0],v[1],&a,&b);
    if(rc) return rc;
    rc=rm26_leg_solve(&m,a,b,0,0,&f,&dl,&dt);
    if(rc) return rc;
    v[0]=a; v[1]=b;
    for(int i=0;i<4;i++) v[i+2]=f.jacobian[i];
    for(int k=0;k<2;k++) {
        double (*fn)(double)=k?sin:cos;
        double e=1000*g->hip_to_thigh_pivot_m*fn(f.input_angle[0]);
        double knee=1000*g->hip_to_knee_m*fn(f.input_angle[0]);
        double ec=1000*g->long_link_to_upper_m*fn(f.long_link_angle+g->long_link_upper_offset_rad);
        v[6+k]=0; v[8+k]=e; v[10+k]=knee;
        v[12+k]=1000*g->hip_to_small_end_m*fn(f.input_angle[1]);
        v[14+k]=e+1000*g->long_link_to_coupler_m*fn(f.long_link_angle);
        v[16+k]=e+ec; v[18+k]=knee+ec;
        v[20+k]=1000*(k?f.wheel_y:f.wheel_x);
    }
    return 0;
}
