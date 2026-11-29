#ifndef VISION_H
#define VISION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float x;
    float y;
    float peak_temp;
    uint32_t frame_id;
    uint32_t timestamp_ms;
    bool iron_detected;
    bool sensor_fault;
} IronTarget;

void vision_start(void);
bool vision_get_target(IronTarget *out);

#endif