#ifndef MOTOR_H
#define MOTOR_H
#include <stdbool.h>

#define MOTOR_ENABLE_BASE  1
#define MOTOR_ENABLE_ELBOW 1

void motor_init(void);
// Call on core 0 every 20 ms. Native MLX90640 pixel coordinates.
void motor_update(float marker_x, float marker_y, bool marker_valid, bool tracking_enabled);
void motor_bench_update(float fraction);
void motor_disable(void);
bool motor_is_moving(void);
int motor_get_position(void);
int motor_get_elbow_position(void);
// Calculate target commands without moving the arm; false if outside limits.
bool motor_solve(float pixel_x, float pixel_y, float *x_mm, float *y_mm, int *base_us, int *elbow_us);
#endif
