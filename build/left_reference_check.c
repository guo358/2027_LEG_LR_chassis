#include <math.h>
#include <stdio.h>
#include "rm26_leg_parameters.h"
int main(void) {
  rm26_leg_model_t m; rm26_leg_pose_t p; float dl, dt;
  const rm26_leg_side_parameters_t *left = &g_rm26_leg_robot_parameters.left;
  rm26_leg_input_mapping_t a=left->input[0], b=left->input[1];
  if (rm26_leg_model_init(&m,&left->linkage,&a,&b) != RM26_LEG_ERR_UNCONFIGURED) return 1;
  a.configured=b.configured=1; a.torque_command_sign=b.torque_command_sign=1;
  if (rm26_leg_model_init(&m,&left->linkage,&a,&b) != RM26_LEG_OK) return 2;
  int status=rm26_leg_solve(&m,-0.433166f,-1.482224f,0,0,&p,&dl,&dt);
  printf("status=%d x=%.6f y=%.6f length=%.6f alpha=%.6f beta=%.6f\n",status,p.wheel_x,p.wheel_y,p.length,p.input_angle[0],p.input_angle[1]);
  if (status || fabsf(p.wheel_x+0.001717826f)>0.00002f || fabsf(p.wheel_y+0.336006878f)>0.00002f || fabsf(p.length-0.336011f)>0.00002f) return 3;
  return 0;
}
