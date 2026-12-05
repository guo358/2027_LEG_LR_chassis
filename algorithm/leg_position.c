/*
 * File: leg_position.c
 *
 * MATLAB Coder version            : 24.2
 * C/C++ source code generated on  : 2025-09-05 09:42:16
 */

/* Include Files */
#include "leg_position.h"
#include <math.h>
#include "inttypes.h"
#include "user_lib.h"
#include "arm_math.h"
/* Function Definitions */
/*
 * LEG_POSITION
 *     POSITION = LEG_POSITION(PHI1,PHI4)
 *
 * Arguments    : double phi1
 *                double phi4
 *                double position[2]
 * Return Type  : void
 */
 typedef double real_T;
 typedef uint8_t boolean_T;
 #define RT_PI 3.14159265358979323846
 static real_T rtNaN;
 static real_T rtInf;
 static real_T rtMinusInf;

 static boolean_T rtIsNaN(real_T value)
{
  return ((value != value) ? 1 : 0);
}
 
static boolean_T rtIsInf(real_T value)
{
  return ((value == rtInf || value == rtMinusInf) ? 1 : 0);
}

 double b_atan2(double y, double x)
{
  double r;
  int i;
  int i1;
  if (rtIsNaN(y) || rtIsNaN(x)) {
    r = rtNaN;
  } else if (rtIsInf(y) && rtIsInf(x)) {
    if (y > 0.0) {
      i = 1;
    } else {
      i = -1;
    }
    if (x > 0.0) {
      i1 = 1;
    } else {
      i1 = -1;
    }
    r = atan2(i, i1);
  } else if (x == 0.0) {
    if (y > 0.0) {
      r = RT_PI / 2.0;
    } else if (y < 0.0) {
      r = -(RT_PI / 2.0);
    } else {
      r = 0.0;
    }
  } else {
    r = atan2(y, x);
  }
  return r;
}

static double serial_clamp_unit(double value)
{
  if (value > 1.0) {
    return 1.0;
  }
  if (value < -1.0) {
    return -1.0;
  }
  return value;
}

// 平面串联二连杆正运动学：phi1为髋关节绝对角(相对水平轴)，phi4为膝关节相对角
void leg_position(double phi1, double phi4, double *L,double *phi0)
{
  double q12 = phi1 + phi4;
  double x = LEG_L1 * cos(phi1) + LEG_L2 * cos(q12);
  double y = LEG_L1 * sin(phi1) + LEG_L2 * sin(q12);
  double len = sqrt(x * x + y * y);

  if (len < SERIAL_LEG_KINEMATICS_EPSILON) {
    *L = 0.0;
    *phi0 = 0.0;
    return;
  }

  *L = len;
  *phi0 = b_atan2(y, x);
}

/*
 * File trailer for leg_position.c
 *
 * [EOF]
 */
void JointToLeg(float phi1, float phi4, float *L, float *phi0)
{
	double l_tmp = 0.0;
	double phi0_tmp = 0.0;
	leg_position((double)phi1, (double)phi4, &l_tmp, &phi0_tmp);
	*L = (float)l_tmp;
	*phi0 = (float)phi0_tmp;
}

//由末端逆解到关节电机角度，用于自启用，给我自启时直接关节电机角度PID控制
void LegToJoint(float L_0,float phi_0,float *phi_1,float *phi_4)
{
	const double denominator = 2.0 * LEG_L1 * LEG_L2;
	const double reachability_tolerance = 1.0e-3;
	double x = (double)L_0 * cos((double)phi_0);
	double y = (double)L_0 * sin((double)phi_0);
	double r_sq = x * x + y * y;
	double cos_q2, q2, q1;

	if (denominator < SERIAL_LEG_KINEMATICS_EPSILON || (double)L_0 < SERIAL_LEG_KINEMATICS_EPSILON) {
		return;
	}

	cos_q2 = (r_sq - LEG_L1 * LEG_L1 - LEG_L2 * LEG_L2) / denominator;
	if (cos_q2 > 1.0 + reachability_tolerance || cos_q2 < -1.0 - reachability_tolerance) {
		return;
	}

	cos_q2 = serial_clamp_unit(cos_q2);

#if (SERIAL_LEG_KNEE_BRANCH >= 0)
	q2 = acos(cos_q2);
#else
	q2 = -acos(cos_q2);
#endif

	q1 = b_atan2(y, x) - b_atan2(LEG_L2 * sin(q2), LEG_L1 + LEG_L2 * cos(q2));

	*phi_1 = rad_format((float)q1);
	*phi_4 = rad_format((float)q2);
}
