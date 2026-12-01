/**
 * onpow.h — driver for one latching ONPOW6116 RGB push button.
 *
 * Handles the switch contact (debounced) and the RGB ring light (PWM).
 */
#pragma once

#include "pico/stdlib.h"

/* Brightness per channel, 0–100 %. */
typedef struct {
    uint8_t red;
    uint8_t green;
    uint8_t blue;
} colour_t;

/* Blue often overpowers green. Lower BLUE_TRIM until cyan looks right. */
#define BLUE_TRIM     60

#define RING_DARK     ((colour_t){   0,   0,         0 })
#define RING_RED      ((colour_t){ 100,   0,         0 })
#define RING_GREEN    ((colour_t){   0, 100,         0 })
#define RING_CYAN     ((colour_t){   0, 100, BLUE_TRIM })
#define RING_YELLOW   ((colour_t){ 100,  60,         0 })

typedef struct {
    const char *name;

    uint button_pin;         /* switch contact; C goes to GND         */
    uint red_pin;
    uint green_pin;
    uint blue_pin;
    bool common_anode;       /* true: COMMON -> 3V3, false: GND       */

    /* internal, managed by onpow.c */
    bool     closed;         /* debounced: contact closed (pin low)   */
    bool     last_raw;
    uint32_t last_change_ms;
} onpow_t;

void onpow_init(onpow_t *b);

/* Call every loop. Returns true when the debounced contact changed. */
bool onpow_update(onpow_t *b);

/* Debounced contact state. Wired to NO: true = latched in.
 * Wired to NC: true = released (not pressed). */
bool onpow_closed(const onpow_t *b);

void onpow_set_colour(const onpow_t *b, colour_t c);
