/*
 * File: leg_force.c
 *
 * MATLAB Coder version            : 24.2
 * C/C++ source code generated on  : 2025-09-05 09:37:58
 */

/* Include Files */
#include "leg_force.h"
#include "leg_position.h"
#include <math.h>

// 平面串联二连杆 VMC 力映射：T = J^T * [F, Tp]^T
void leg_force(double F, double Tp, double phi1, double phi4, double T[2])
{
  double q12 = phi1 + phi4;
  double x = LEG_L1 * cos(phi1) + LEG_L2 * cos(q12);
  double y = LEG_L1 * sin(phi1) + LEG_L2 * sin(q12);
  double L_sq = x * x + y * y;
  double L = sqrt(L_sq);

  if (L < SERIAL_LEG_KINEMATICS_EPSILON) {
    T[0] = 0.0;
    T[1] = 0.0;
    return;
  }

  double dx_dq1 = -LEG_L1 * sin(phi1) - LEG_L2 * sin(q12);
  double dy_dq1 =  LEG_L1 * cos(phi1) + LEG_L2 * cos(q12);
  double dx_dq2 = -LEG_L2 * sin(q12);
  double dy_dq2 =  LEG_L2 * cos(q12);

  double j00 = (x * dx_dq1 + y * dy_dq1) / L;
  double j01 = (x * dx_dq2 + y * dy_dq2) / L;
  double j10 = (x * dy_dq1 - y * dx_dq1) / L_sq;
  double j11 = (x * dy_dq2 - y * dx_dq2) / L_sq;

  T[0] = j00 * F + j10 * Tp;
  T[1] = j01 * F + j11 * Tp;
}

/*
 * File trailer for leg_force.c
 *
 * [EOF]
 */
