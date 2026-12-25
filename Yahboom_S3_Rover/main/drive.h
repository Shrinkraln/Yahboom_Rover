#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct { float x, y, w; } Twist;
typedef struct {
    bool four;
    float k;                      // (track + wheelbase)/2 or track/2, m
    float metres_per_tick;
    int deadband, ceiling;
} Geometry;

typedef enum {
    READY=0, DISABLED, NO_LINK, NO_SCAN, BLIND, OBSTACLE, TIMEOUT,
    INVALID, NEED_ZERO, RUN_LIMIT, ESTOP, FEEDBACK, OVERRUN
} Reason;
typedef struct {
    Twist cmd;
    int64_t received;
    bool link, estop, enabled, valid;
    int64_t scan_at;
    bool covered, near;
} Input;
typedef struct {
    bool armed;
    Reason latch;
    int64_t run_at;
    float integral[4], filtered[4], stalled[4];
    int pwm[4];
    Twist pose, measured;
    int64_t counts[4];
} Drive;
void inverse(Geometry g, Twist v, float s[4]);
Twist forward(Geometry g, const float s[4]);
Reason control(Drive *d, Geometry g, Input in, int64_t now, float dt, const int ticks[4]);
