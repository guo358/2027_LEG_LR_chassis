#ifndef CHASSIS_ZERO_SPEED_H
#define CHASSIS_ZERO_SPEED_H
#include <stdint.h>

typedef struct {
    uint32_t tick, settled_ms, centered_ms, start_ms;
    float height, filtered, integral, trim;
    int8_t start_dir;
    uint8_t initialized, armed;
} zero_speed_t;

/* 50 Hz, metres and seconds except for the 1 ms tick. Positive wheel speeds
 * both mean forward. Returns a velocity adjustment, never a motor command. */
float chassis_zero_speed_step(zero_speed_t *s, uint32_t tick, int enabled,
    float vx, float height, float left, float right);
#endif
