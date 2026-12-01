/**
 * onpow.c — latching ONPOW6116 RGB push button driver.
 */
#include "onpow.h"
#include "hardware/pwm.h"

/* PWM: 150 MHz / 150 / 1000 = 1 kHz */
#define PWM_CLKDIV   150.0f
#define PWM_WRAP     999

#define DEBOUNCE_MS  30

static void set_channel(uint pin, uint8_t percent, bool common_anode) {
    if (percent > 100) percent = 100;

    uint16_t level = (uint16_t)(percent * (PWM_WRAP + 1) / 100);
    if (common_anode) {
        level = (PWM_WRAP + 1) - level;   /* pin sinks current: low = on */
    }
    pwm_set_gpio_level(pin, level);
}

static void pwm_pin_init(uint pin, bool common_anode) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, PWM_CLKDIV);
    pwm_config_set_wrap(&cfg, PWM_WRAP);
    pwm_init(pwm_gpio_to_slice_num(pin), &cfg, true);

    set_channel(pin, 0, common_anode);    /* start dark */
}

static inline bool read_closed(const onpow_t *b) {
    return !gpio_get(b->button_pin);      /* contact closed pulls pin to GND */
}

void onpow_init(onpow_t *b) {
    gpio_init(b->button_pin);
    gpio_set_dir(b->button_pin, GPIO_IN);
    gpio_pull_up(b->button_pin);

    pwm_pin_init(b->red_pin,   b->common_anode);
    pwm_pin_init(b->green_pin, b->common_anode);
    pwm_pin_init(b->blue_pin,  b->common_anode);

    sleep_ms(1);                          /* let the pull-up settle */

    b->closed         = read_closed(b);
    b->last_raw       = b->closed;
    b->last_change_ms = to_ms_since_boot(get_absolute_time());
}

bool onpow_update(onpow_t *b) {
    bool     raw = read_closed(b);
    uint32_t now = to_ms_since_boot(get_absolute_time());

    if (raw != b->last_raw) {             /* contacts moved: restart timer */
        b->last_raw       = raw;
        b->last_change_ms = now;
    }

    if (raw != b->closed && (now - b->last_change_ms) >= DEBOUNCE_MS) {
        b->closed = raw;                  /* settled in a new position */
        return true;
    }
    return false;
}

bool onpow_closed(const onpow_t *b) {
    return b->closed;
}

void onpow_set_colour(const onpow_t *b, colour_t c) {
    set_channel(b->red_pin,   c.red,   b->common_anode);
    set_channel(b->green_pin, c.green, b->common_anode);
    set_channel(b->blue_pin,  c.blue,  b->common_anode);
}
