/**
 * state_machine.h — OFF / HOLD / TRACK / FAULT.
 *
 * Owner: Alex.
 */
#pragma once

#include "system_types.h"

void state_machine_init(void);

system_outputs_t state_machine_update(const control_inputs_t *in,
                                      const camera_data_t    *cam,
                                      const motor_status_t   *mot,
                                      bool                    overcurrent);

const char *state_name(system_state_t s);
const char *fault_name(fault_reason_t f);
