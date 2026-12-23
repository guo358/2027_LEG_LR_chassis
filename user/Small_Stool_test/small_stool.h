#ifndef SMALL_STOOL_H
#define SMALL_STOOL_H
#include "chassis_task.h"
/* BAL200 only. One side, no chain or extra chassis payload.
 * At rest the ground carries the wheel directly. Approximate the moving
 * leg COM as halfway between the grounded wheel and the hip. */
#define STOOL_HIP_KG    3.35f
#define STOOL_LEG_KG    1.15f
#define STOOL_WHEEL_KG  0.70f
#define STOOL_GRAVITY   9.81f
#define STOOL_GROUND_N  ((STOOL_HIP_KG + STOOL_LEG_KG + STOOL_WHEEL_KG) * STOOL_GRAVITY)
#define STOOL_SUPPORT_N ((STOOL_HIP_KG + 0.5f * STOOL_LEG_KG) * STOOL_GRAVITY)

void small_stool_update(void);
uint8_t small_stool_apply(chassis_move_t *move);
typedef enum { STOOL_WAIT, STOOL_LOADING, STOOL_BALANCE, STOOL_TRIP } stool_phase_t;
stool_phase_t small_stool_phase(void);
void small_stool_reset(void);
void small_stool_balance(chassis_move_t *move);
#endif
