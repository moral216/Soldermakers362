#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float x;            // 0.0 to 31.0
    float y;            // 0.0 to 23.0
    float peak_temp;    // Hottest pixel in °C
    uint32_t frame_id;  // Increments on every processed frame
    bool iron_detected;
} IronTarget;

void vision_start(void);
bool vision_get_target(IronTarget *out);