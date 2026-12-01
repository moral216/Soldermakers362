#include "motor.h"
#include "pin_config.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include <math.h>

#define BASE_PIN  PIN_ARM_SERVO_1
#define ELBOW_PIN PIN_ARM_SERVO_2

// Geometry: camera faces forward (+Y) and down; +X is right.
#define LINK_1_MM 160.0f
#define LINK_2_MM 160.0f
#define CAMERA_HEIGHT_MM 80.0f
#define CAMERA_TILT_DEG 45.0f
#define CAMERA_HFOV_DEG 110.0f
#define CAMERA_VFOV_DEG 75.0f
#define CAMERA_X_MM 0.0f
#define CAMERA_Y_MM 0.0f
#define CAMERA_FLIP_X 0
#define CAMERA_FLIP_Y 0

// Angles measured clockwise from forward (+Y), viewed from above.
// At 1500 us, mount the base at -45 deg and elbow at +90 deg
// for the default elbow configuration. Calibrate before attaching the arm.
#define BASE_CENTER_DEG (-45.0f)
#define ELBOW_CENTER_DEG 90.0f
#define BASE_DEG_PER_US 0.18f
#define ELBOW_DEG_PER_US 0.18f
#define BASE_REVERSE 0
#define ELBOW_REVERSE 0
#define BASE_MIN  1100
#define BASE_MAX  1900

#define ELBOW_MIN 1100
#define ELBOW_MAX 1900
#define CENTER_US 1500
#define MOTOR_STEP 5
#define MOTOR_DEADBAND 8
#define RAD (3.14159265358979323846f / 180.0f)

_Static_assert(BASE_PIN != PIN_MLX_SDA && BASE_PIN != PIN_MLX_SCL, "Base conflicts with camera");
_Static_assert(ELBOW_PIN != PIN_MLX_SDA && ELBOW_PIN != PIN_MLX_SCL, "Elbow conflicts with camera");
_Static_assert(BASE_PIN % 2 == 0 && ELBOW_PIN == BASE_PIN + 1, "Expected shared PWM slice A/B");
_Static_assert(BASE_MIN <= CENTER_US && CENTER_US <= BASE_MAX, "Base center outside limits");
_Static_assert(ELBOW_MIN <= CENTER_US && CENTER_US <= ELBOW_MAX, "Elbow center outside limits");

static int base_position = CENTER_US;
static int elbow_position = CENTER_US;
static bool moving = false;
static bool disabled = true;

bool motor_solve(float px, float py, float *x_mm, float *y_mm,
                 int *base_us, int *elbow_us) {
    if (x_mm) *x_mm = NAN;
    if (y_mm) *y_mm = NAN;
    if (!isfinite(px) || !isfinite(py) || px < 0 || px > 31 || py < 0 || py > 23) return false;
    if (CAMERA_FLIP_X) px = 31.0f - px;
    if (CAMERA_FLIP_Y) py = 23.0f - py;

    // Pinhole approximation: project the camera ray onto the target plane.
    float u = (px - 15.5f) * tanf(CAMERA_HFOV_DEG * RAD / 2.0f) / 16.0f;
    float v = (py - 11.5f) * tanf(CAMERA_VFOV_DEG * RAD / 2.0f) / 12.0f;
    float s = sinf(CAMERA_TILT_DEG * RAD);
    float c = cosf(CAMERA_TILT_DEG * RAD);
    float down = s + v * c;
    if (down <= 0.001f) return false;
    float x = CAMERA_X_MM + CAMERA_HEIGHT_MM * u / down;
    float y = CAMERA_Y_MM + CAMERA_HEIGHT_MM * (c - v * s) / down;
    if (x_mm) *x_mm = x;
    if (y_mm) *y_mm = y;
    // Find the closest achievable Cartesian position, subject to the
    // calibrated PWM limits. Enumerate elbow pulses; for each elbow angle,
    // choose the base pulse that points its resultant link vector toward
    // the target as closely as possible. No independent IK angle clipping.
    if (!isfinite(x) || !isfinite(y)) return false;
    float target_angle = atan2f(x, y);
    float target_radius = hypotf(x, y);
    const float base_sign = BASE_REVERSE ? -1.0f : 1.0f;
    const float elbow_sign = ELBOW_REVERSE ? -1.0f : 1.0f;
    float base_mid = 0.5f * (BASE_MIN + BASE_MAX);
    float base_mid_angle = (BASE_CENTER_DEG + base_sign *
                           (base_mid - CENTER_US) * BASE_DEG_PER_US) * RAD;
    float best_error = INFINITY;
    int best_b = CENTER_US, best_e = CENTER_US;
    int best_motion = 0;
    for (int e = ELBOW_MIN; e <= ELBOW_MAX; ++e) {
        float a2 = (ELBOW_CENTER_DEG + elbow_sign *
                    (e - CENTER_US) * ELBOW_DEG_PER_US) * RAD;
        // Resultant vector at base angle zero.
        float lx = LINK_2_MM * sinf(a2);
        float ly = LINK_1_MM + LINK_2_MM * cosf(a2);
        float radius = hypotf(lx, ly);
        float offset = atan2f(lx, ly);
        float delta = remainderf(target_angle - offset - base_mid_angle,
                                  360.0f * RAD);
        float b_float = base_mid + base_sign * delta / (RAD * BASE_DEG_PER_US);
        if (b_float < BASE_MIN) b_float = BASE_MIN;
        if (b_float > BASE_MAX) b_float = BASE_MAX;
        int b = (int)lroundf(b_float);
        // Cartesian squared error in polar form, stable near exact matches.
        float a1 = (BASE_CENTER_DEG + base_sign *
                    (b - CENTER_US) * BASE_DEG_PER_US) * RAD;
        float dr = target_radius - radius;
        float sh = sinf(0.5f * (a1 + offset - target_angle));
        float error = dr * dr + 4.0f * target_radius * radius * sh * sh;
        int motion = (b > base_position ? b - base_position : base_position - b) +
                     (e > elbow_position ? e - elbow_position : elbow_position - e);
        if (error < best_error || (error == best_error && motion < best_motion)) {
            best_error = error;
            best_motion = motion;
            best_b = b;
            best_e = e;
        }
    }
    if (!isfinite(best_error)) return false;
    if (base_us) *base_us = best_b;
    if (elbow_us) *elbow_us = best_e;
    return true;
}

static int move_toward(int current, int target) {
    int err = target - current;
    if (err > MOTOR_DEADBAND) return current + MOTOR_STEP;
    if (err < -MOTOR_DEADBAND) return current - MOTOR_STEP;
    return current;
}

static void command(int b, int e) {
    int old_b = base_position, old_e = elbow_position;
    if (MOTOR_ENABLE_BASE) base_position = move_toward(base_position, b);
    if (MOTOR_ENABLE_ELBOW) elbow_position = move_toward(elbow_position, e);
    moving = old_b != base_position || old_e != elbow_position;
    pwm_set_both_levels(pwm_gpio_to_slice_num(BASE_PIN),
                        MOTOR_ENABLE_BASE ? base_position : 0,
                        MOTOR_ENABLE_ELBOW ? elbow_position : 0);
}

void motor_init(void) {
    uint slice = pwm_gpio_to_slice_num(BASE_PIN);
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv(&config, clock_get_hz(clk_sys) / 1000000.0f);
    pwm_config_set_wrap(&config, 19999);
    pwm_init(slice, &config, false);
    base_position = elbow_position = CENTER_US;
    moving = disabled = false;
    pwm_set_both_levels(slice, MOTOR_ENABLE_BASE ? CENTER_US : 0,
                        MOTOR_ENABLE_ELBOW ? CENTER_US : 0);
    if (MOTOR_ENABLE_BASE) gpio_set_function(BASE_PIN, GPIO_FUNC_PWM);
    if (MOTOR_ENABLE_ELBOW) gpio_set_function(ELBOW_PIN, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
}

void motor_update(float px, float py, bool valid, bool enabled) {
    moving = false;
    int b, e;
    if (disabled || !valid || !enabled || !motor_solve(px, py, NULL, NULL, &b, &e)) return;
    command(b, e);
}

void motor_bench_update(float fraction) {
    moving = false;
    if (disabled || !isfinite(fraction) || fraction < 0 || fraction > 1) return;
    command(BASE_MIN + (int)lroundf(fraction * (BASE_MAX - BASE_MIN)),
            ELBOW_MIN + (int)lroundf(fraction * (ELBOW_MAX - ELBOW_MIN)));
}

void motor_disable(void) {
    disabled = true;
    moving = false;
    pwm_set_both_levels(pwm_gpio_to_slice_num(BASE_PIN), 0, 0);
}
bool motor_is_moving(void) { return moving; }
int motor_get_position(void) { return base_position; }
int motor_get_elbow_position(void) { return elbow_position; }
