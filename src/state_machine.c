/**
 * state_machine.c — OFF / HOLD / TRACK / FAULT.
 *
 * Rules:
 *   - Any fault (e-stop, overcurrent, motor fault) -> FAULT immediately.
 *   - FAULT is latched. To clear it: the fault must be gone AND the power
 *     button must be switched OFF. It never jumps straight back to running.
 *   - If the power button is already ON at boot, it must be switched OFF
 *     once before the system will start.
 *   - Power ON -> HOLD or TRACK, set by the hold/track switch.
 *   - In TRACK, the arm only moves while the marker is visible and the
 *     motors are homed; otherwise it holds still.
 */
#include "state_machine.h"

static system_state_t state = STATE_OFF;
static fault_reason_t fault = FAULT_NONE;
static bool           armed = false;   /* power has been seen OFF since boot */

void state_machine_init(void) {
    state = STATE_OFF;
    fault = FAULT_NONE;
    armed = false;
}

static fault_reason_t active_fault(const control_inputs_t *in,
                                   const motor_status_t   *mot,
                                   bool                    overcurrent) {
    if (!in->estop_ok)    return FAULT_ESTOP;
    if (overcurrent)      return FAULT_OVERCURRENT;
    if (mot->motor_fault) return FAULT_MOTOR;
    return FAULT_NONE;
}

system_outputs_t state_machine_update(const control_inputs_t *in,
                                      const camera_data_t    *cam,
                                      const motor_status_t   *mot,
                                      bool                    overcurrent) {
    fault_reason_t now_fault = active_fault(in, mot, overcurrent);

    /* 1. Faults always win. Keep the first reason that tripped. */
    if (now_fault != FAULT_NONE && state != STATE_FAULT) {
        state = STATE_FAULT;
        fault = now_fault;
    }

    /* 2. Normal operation, or clearing a fault. */
    if (state == STATE_FAULT) {
        if (now_fault == FAULT_NONE && !in->power_on) {
            state = STATE_OFF;            /* deliberate reset: power switched off */
            fault = FAULT_NONE;
        }
    } else if (!in->power_on) {
        state = STATE_OFF;
        armed = true;
    } else if (!armed) {
        state = STATE_OFF;                /* power was already on at boot */
    } else {
        state = in->track_selected ? STATE_TRACK : STATE_HOLD;
    }

    /* 3. Outputs. */
    system_outputs_t out = {
        .state          = state,
        .fault          = fault,
        .motor_enable   = (state == STATE_HOLD || state == STATE_TRACK),
        .motion_allowed = (state == STATE_TRACK) && cam->marker_valid && mot->homed,
    };
    return out;
}

const char *state_name(system_state_t s) {
    switch (s) {
        case STATE_OFF:   return "OFF";
        case STATE_HOLD:  return "HOLD";
        case STATE_TRACK: return "TRACK";
        case STATE_FAULT: return "FAULT";
    }
    return "?";
}

const char *fault_name(fault_reason_t f) {
    switch (f) {
        case FAULT_NONE:        return "none";
        case FAULT_ESTOP:       return "E-STOP";
        case FAULT_OVERCURRENT: return "OVERCURRENT";
        case FAULT_MOTOR:       return "MOTOR";
    }
    return "?";
}
