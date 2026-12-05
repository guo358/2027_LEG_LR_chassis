/*
 * File: leg_speed.c
 *
 * MATLAB Coder version            : 24.2
 * C/C++ source code generated on  : 2025-09-05 09:43:37
 */

/* Include Files */
#include "leg_speed.h"
#include "leg_position.h"
#include <math.h>

// 平面串联二连杆速度雅可比：[d_L, d_phi0]^T = J * [d_phi1, d_phi4]^T
void leg_speed(double d_phi1, double d_phi4, double phi1, double phi4,
               double *d_T,double *d_phi0)
{
  double q12 = phi1 + phi4;
  double x = LEG_L1 * cos(phi1) + LEG_L2 * cos(q12);
  double y = LEG_L1 * sin(phi1) + LEG_L2 * sin(q12);
  double L_sq = x * x + y * y;
  double L = sqrt(L_sq);

  if (L < SERIAL_LEG_KINEMATICS_EPSILON) {
    *d_T = 0.0;
    *d_phi0 = 0.0;
    return;
  }

  double dx_dq1 = -LEG_L1 * sin(phi1) - LEG_L2 * sin(q12);
  double dy_dq1 =  LEG_L1 * cos(phi1) + LEG_L2 * cos(q12);
  double dx_dq2 = -LEG_L2 * sin(q12);
  double dy_dq2 =  LEG_L2 * cos(q12);

  double j00 = (x * dx_dq1 + y * dy_dq1) / L;
  double j01 = (x * dx_dq2 + y * dy_dq2) / L;
  // phi0 = atan2(y, x)
  double j10 = (x * dy_dq1 - y * dx_dq1) / L_sq;
  double j11 = (x * dy_dq2 - y * dx_dq2) / L_sq;

  *d_T = j00 * d_phi1 + j01 * d_phi4;
  *d_phi0 = j10 * d_phi1 + j11 * d_phi4;
}

/*
 * File trailer for leg_speed.c
 *
 * [EOF]
 */
