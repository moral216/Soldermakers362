/**
 * system_types.h — shared interface between every subsystem.
 *
 * Owner: Alex (integration). Every module talks to the others ONLY
 * through these types, so each person can develop independently.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ---------- Overall system state ---------- */
typedef enum {
    STATE_OFF,      /* power switch off, motors unpowered            */
    STATE_HOLD,     /* motors powered, arm holds its position         */
    STATE_TRACK,    /* arm follows the marker                         */
    STATE_FAULT     /* e-stop or overcurrent: motors cut, needs reset */
} system_state_t;

typedef enum {
    FAULT_NONE,
    FAULT_ESTOP,
    FAULT_OVERCURRENT,
    FAULT_MOTOR
} fault_reason_t;

/* ---------- Camera module (Priyanshu) -> integration ---------- */
typedef struct {
    uint8_t  marker_x;       /* 0–159, left to right   */
    uint8_t  marker_y;       /* 0–119, top to bottom   */
    bool     marker_valid;   /* marker found this frame */
    uint32_t frame_count;    /* increments every frame (detects a frozen camera) */
} camera_data_t;

/* ---------- Motor module (Ilia) -> integration ---------- */
typedef struct {
    bool moving;
    bool at_target;
    bool motor_fault;
    bool homed;              /* position known (after a re-home) */
} motor_status_t;

/* ---------- Buttons -> state machine ---------- */
typedef struct {
    bool power_on;           /* power button latched in          */
    bool track_selected;     /* hold/track switch set to TRACK   */
    bool estop_ok;           /* e-stop released and wire intact  */
} control_inputs_t;

/* ---------- State machine -> everyone ---------- */
typedef struct {
    system_state_t state;
    fault_reason_t fault;
    bool motor_enable;       /* motor power allowed (relay on)          */
    bool motion_allowed;     /* motors may move toward the marker now   */
} system_outputs_t;
