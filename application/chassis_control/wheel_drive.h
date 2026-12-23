#ifndef LR_WHEEL_DRIVE_H
#define LR_WHEEL_DRIVE_H

/* LR logical motor axes: forward motion gives negative left and positive
 * right rpm. Flip a polarity only if that motor is reversed relative to LR.
 * Apply it once at each physical boundary (feedback and outgoing CAN). */
#ifndef LR_WHEEL_LEFT_POLARITY
#define LR_WHEEL_LEFT_POLARITY  (+1)
#endif
#ifndef LR_WHEEL_RIGHT_POLARITY
#define LR_WHEEL_RIGHT_POLARITY (+1)
#endif
#if (LR_WHEEL_LEFT_POLARITY != 1 && LR_WHEEL_LEFT_POLARITY != -1) || \
    (LR_WHEEL_RIGHT_POLARITY != 1 && LR_WHEEL_RIGHT_POLARITY != -1)
#error "Wheel polarity must be +1 or -1"
#endif

#define LR_WHEEL_RATIO 15.76f
#define LR_WHEEL_RAD_PER_RPM (3.141592654f / (30.0f * LR_WHEEL_RATIO))
#define LR_WHEEL_RAD_PER_COUNT (6.283185307f / (8192.0f * LR_WHEEL_RATIO))
/* M3508: 0.30 Nm/A at the stock 3591:187 reduction. C620: 20 A = 16384. */
#define LR_WHEEL_NM_PER_COUNT ((20.0f / 16384.0f) * 0.30f * LR_WHEEL_RATIO / (3591.0f / 187.0f))
#define LR_WHEEL_CURRENT_PER_NM (1.0f / LR_WHEEL_NM_PER_COUNT)
#endif
