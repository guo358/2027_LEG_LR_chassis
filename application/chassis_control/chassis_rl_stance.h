#ifndef CHASSIS_RL_STANCE_H
#define CHASSIS_RL_STANCE_H

/* Deployment height command, independent of the policy's training zero. */
#define RL_DEFAULT_HEIGHT_M 0.300f

/* RM26 FK: ~235 mm hip-to-axle plus a 65 mm wheel radius.
 * Policy order is crank, thigh on both sides. Recovery only. */
#define RL_RECOVER_EXTENSION_RAD 0.140f

#endif
