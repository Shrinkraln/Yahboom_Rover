#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif
#ifdef CONFIG_ROVER_X3_HALF_DEGREE
#define X3_SCALE 2
#else
#define X3_SCALE 1
#endif
#define X3_TURN (360 * X3_SCALE)
#define BINS (X3_TURN + 1)

// Include the boundary despite float conversion from quarter-millimetre readings.
static inline bool x3_near(float metres, int stop_mm)
{
    return metres <= stop_mm * .001f + 1e-6f;
}

typedef struct {
    float ranges[BINS], period, minimum;
    int64_t at;
    unsigned sector_mask;
    bool covered;
} Scan;

typedef struct {
    uint8_t buf[170];
    int pos;
    int64_t start;
    unsigned good, bad, points;
    bool corrupt;
    float ranges[BINS];
    float last_min;
} Parser;
typedef enum { PARTIAL, PACKET, REVOLUTION, CORRUPT } ParseEvent;
ParseEvent x3_feed(Parser *p, uint8_t byte, int64_t now, Scan *out);
