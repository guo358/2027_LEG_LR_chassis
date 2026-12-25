"""Check inverse solutions by independent forward evaluation."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
code=r'''
#include <math.h>
#include <stdio.h>
#include "rm26_leg_parameters.h"
#include <assert.h>
int main(void){
 for(int i=0;i<2;i++){
 const rm26_leg_side_parameters_t *s=i?&g_rm26_leg_robot_parameters.right:&g_rm26_leg_robot_parameters.left;
 rm26_leg_model_t m;rm26_leg_model_init(&m,&s->linkage,&s->input[0],&s->input[1]);
 for(int stage=0;stage<3;stage++){
 int bad=0,wrong=0,valid=0;float max=0;
 for(int j=0;j<24;j++)for(int k=0;k<24;k++){
 float x,y,dl,dt,a=stage==0?(j-12)*.261799388f:stage==1?1.57f:(i?.78f:-.78f),h=stage==0?.30f:.12f;
 rm26_leg_pose_t p;
 float q1=(k-12)*.261799388f,q2=(j-12)*.261799388f;
 rm26_leg_solve(&m,q1,q2,0,0,&p,&dl,&dt);
 if(!isfinite(p.length)||!isfinite(dt)||p.length<.12f||p.length>.37f)continue;
 valid++;
 if(stage==0)a=p.theta-.3f;
 assert(rm26_leg_inverse(&m,h,a,q1,q2,&x,&y)==RM26_LEG_OK);
 assert(rm26_leg_solve(&m,x,y,0,0,&p,&dl,&dt)==RM26_LEG_OK);
 float err=hypotf(p.wheel_x-h*cosf(a),p.wheel_y-h*sinf(a));
 if(!isfinite(err))bad++;else if(err>.001f)wrong++;if(isfinite(err)&&err>max)max=err;
 }
 assert(valid && !bad && !wrong && max<.00001f);
 printf("%s stage %d: nonfinite=%d finite_error_over_1mm=%d seeds=%d max_finite_error=%.2f mm\n",i?"right":"left",stage,bad,wrong,valid,max*1000);
 }}
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'check.c';p.write_text(code,encoding='utf8')
 exe=p.with_suffix('.exe')
 subprocess.run(['gcc','-std=c11','-Ialgorithm',p,'algorithm/rm26_leg_model.c','algorithm/rm26_leg_parameters.c','-lm','-o',exe],check=True,cwd=root)
 subprocess.run([exe],check=True)
