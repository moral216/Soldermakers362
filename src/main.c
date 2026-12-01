// Core 0: motor control and logging. Core 1: thermal vision.
#include <stdio.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "vision.h"
#include "motor.h"

#define MOTOR_TEST_MODE 0
// 0 = log IK only (no PWM). 1 = detached-servo tracking test.
#define TRACK_OUTPUT_ENABLE 1
#define CAMERA_TIMEOUT_MS 1000u
#define MOTOR_UPDATE_MS 20u

int main(void) {
    stdio_init_all();
    sleep_ms(2000);
#if MOTOR_TEST_MODE
    motor_init();
    uint32_t start = to_ms_since_boot(get_absolute_time());
    while (1) {
        uint32_t phase = ((to_ms_since_boot(get_absolute_time()) - start) / 3000u) % 3u;
        motor_bench_update(phase == 0 ? 0.5f : phase == 1 ? 0.0f : 1.0f);
        sleep_ms(MOTOR_UPDATE_MS);
    }
#else
    if (TRACK_OUTPUT_ENABLE) motor_init();
    printf("Planar arm: camera + IK (%s)\n", TRACK_OUTPUT_ENABLE ? "PWM ON" : "log only");
    vision_start();
    uint32_t last_frame = 0;
    bool last_valid = false;
    bool first = true;
    while (1) {
        IronTarget t = {0};
        bool available = vision_get_target(&t);
        uint32_t now = to_ms_since_boot(get_absolute_time());
        bool fresh = available && (uint32_t)(now - t.timestamp_ms) <= CAMERA_TIMEOUT_MS;
        bool valid = fresh && t.iron_detected && !t.sensor_fault;
        if (TRACK_OUTPUT_ENABLE) motor_update(t.x, t.y, valid, true);
        if (first || valid != last_valid || (available && t.frame_id != last_frame)) {
            if (valid) {
                float x, y;
                int b, e;
                bool reachable = motor_solve(t.x, t.y, &x, &y, &b, &e);
                printf("PIX %.2f %.2f | MM %.1f %.1f | ", t.x, t.y, x, y);
                if (reachable) printf("TARGET %d %d us\n", b, e);
                else printf("HOLD: outside joint/workspace limits\n");
            } else {
                printf("HOLD: %s\n", !available ? "waiting for camera" : t.sensor_fault ? "sensor fault" : !fresh ? "stale frame" : "target lost");
            }
            last_frame = t.frame_id;
            last_valid = valid;
            first = false;
        }
        sleep_ms(MOTOR_UPDATE_MS);
    }
#endif
    return 0;
}

// ALEX CODE
/*
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"

#define TEMP_ADC_INPUT  (NUM_ADC_CHANNELS - 1)  
#define ADC_VREF        3.3f
#define ADC_MAX         4095.0f
#define N_AVG           64

int main(void)
{
    stdio_init_all();
    sleep_ms(2000);                      

    adc_init();
    adc_set_temp_sensor_enabled(true);
    adc_select_input(TEMP_ADC_INPUT);

    printf("\n=== RP2350 ADC self-test (no wiring) ===\n");
    printf("Reading internal temperature sensor on ADC input %d\n\n", TEMP_ADC_INPUT);

    while (true) {
        uint32_t sum = 0;
        for (int i = 0; i < N_AVG; i++) {
            sum += adc_read();
        }
        float raw     = (float)sum / N_AVG;
        float volts   = raw * ADC_VREF / ADC_MAX;
        float temp_c  = 27.0f - (volts - 0.706f) / 0.001721f;

        printf("raw %6.1f   voltage %.4f V   chip temp %5.1f C\n", raw, volts, temp_c);
        sleep_ms(500);
    }
}
*/

