/**
 * current_monitor.c — motor current via ADC, sustained-overcurrent detection.
 *
 * Conversion:   V = raw × 3.3 / 4095
 *               I = |V − V₀| / S        (V₀ = output at 0 A, S = volts per amp)
 * Filter:       I_f ← I_f + α (I − I_f)
 * Trip:         I_f > I_limit continuously for ≥ OVERCURRENT_MS
 *
 * The defaults suit a TEST POTENTIOMETER (3V3 – wiper – GND):
 * V₀ = 0 V and S = 1 V/A, so the knob reads 0–3.3 "A" and anything past
 * about halfway (1.5 V) held for 0.5 s counts as an overcurrent.
 * Change these for the real sensor.
 */
#include "current_monitor.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"

/* ---------- ADC (Proton is an RP2350B: ADC0 is GP40) ---------- */
#define CURRENT_ADC_PIN     40
#define CURRENT_ADC_INPUT   0
#define ADC_VREF            3.3f
#define ADC_MAX             4095.0f

/* ---------- Sensor ---------- */
#define SENSOR_ZERO_V       0.0f    /* V₀: output at 0 A          */
#define SENSOR_V_PER_A      1.0f    /* S: sensitivity in V per A  */

/* ---------- Fault detection ---------- */
#define CURRENT_LIMIT_A     1.5f
#define OVERCURRENT_MS      500     /* must stay over the limit this long */
#define FILTER_ALPHA        0.05f   /* at 1 kHz: time constant ≈ 20 ms    */
#define SAMPLE_PERIOD_MS    1

static float    filtered_amps   = 0.0f;
static uint32_t last_sample_ms  = 0;
static uint32_t over_since_ms   = 0;
static bool     over_limit      = false;
static bool     sustained       = false;

void current_monitor_init(void) {
    if (!CURRENT_SENSOR_ENABLED) return;

    adc_init();
    adc_gpio_init(CURRENT_ADC_PIN);
    adc_select_input(CURRENT_ADC_INPUT);
}

void current_monitor_update(void) {
    if (!CURRENT_SENSOR_ENABLED) return;

    uint32_t now = to_ms_since_boot(get_absolute_time());
    if ((now - last_sample_ms) < SAMPLE_PERIOD_MS) return;
    last_sample_ms = now;

    float volts = adc_read() * ADC_VREF / ADC_MAX;
    float amps  = fabsf(volts - SENSOR_ZERO_V) / SENSOR_V_PER_A;

    filtered_amps += FILTER_ALPHA * (amps - filtered_amps);

    if (filtered_amps > CURRENT_LIMIT_A) {
        if (!over_limit) {
            over_limit    = true;
            over_since_ms = now;
        }
        sustained = (now - over_since_ms) >= OVERCURRENT_MS;
    } else {
        over_limit = false;
        sustained  = false;
    }
}

float current_monitor_amps(void) {
    return filtered_amps;
}

bool current_monitor_overcurrent(void) {
    return sustained;
}
