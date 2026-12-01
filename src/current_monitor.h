/**
 * current_monitor.h — motor current via ADC, sustained-overcurrent detection.
 *
 * Owner: Alex.
 */
#pragma once

#include <stdbool.h>

/* 0 = nothing on the ADC pin yet (current always reads 0 A).
 * 1 = sensor (or a test potentiometer) wired to the ADC pin. */
#define CURRENT_SENSOR_ENABLED  0

void  current_monitor_init(void);

/* Call every loop; samples the ADC at a fixed rate internally. */
void  current_monitor_update(void);

/* Filtered motor current in amps. */
float current_monitor_amps(void);

/* True while the current has stayed above the limit for the full trip time. */
bool  current_monitor_overcurrent(void);
