#include "vision.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/sync.h"
#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"
#include <math.h>
#include <stddef.h>

#define MLX90640_ADDR 0x33
#define MLX_REFRESH_RATE_8HZ 0x04
#define MLX_EMISSIVITY 0.75f
#define MLX_TA_SHIFT_C 8.0f
#define MLX_MAX_CONSECUTIVE_ERRORS 5

// Relative-to-scene + absolute floor thresholds (handles low-emissivity tips while rejecting hands)
#define IRON_DETECT_DELTA_ON_C 35.0f
#define IRON_DETECT_DELTA_OFF_C 25.0f
#define IRON_DETECT_FLOOR_ON_C 65.0f
#define IRON_DETECT_FLOOR_OFF_C 55.0f
#define IRON_PIXEL_MIN_C 55.0f
#define IRON_PEAK_WINDOW_C 15.0f

// EMA smoothing factor (0.0 = frozen, 1.0 = raw/unfiltered)
#define CENTROID_EMA_ALPHA         0.35f

static uint32_t core1_stack[2048];

static uint16_t ee_data[MLX90640_EEPROM_DUMP_NUM];
static uint16_t frame_data[834];
static paramsMLX90640 mlx_params;
static float temp_map[MLX90640_PIXEL_NUM];

// Shared state between Core 1 (writer) and Core 0 (reader)
static critical_section_t target_lock;
static IronTarget latest_target = {0};
static bool has_valid_frame = false;
static bool vision_started = false;

static IronTarget compute_centroid(const float *temps, bool was_detected,
                                   float prev_x, float prev_y,
                                   uint32_t frame_id, uint32_t now_ms) {
    IronTarget result = {
        .x = 0.0f,
        .y = 0.0f,
        .peak_temp = -1000.0f,
        .frame_id = frame_id,
        .timestamp_ms = now_ms,
        .iron_detected = false,
        .sensor_fault = false,
    };

    float max_temp = -1000.0f;
    float sum_temp = 0.0f;
    int valid_count = 0;

    for (int i = 0; i < MLX90640_PIXEL_NUM; i++) {
        float t = temps[i];
        if (!isnan(t)) {
            sum_temp += t;
            valid_count++;
            if (t > max_temp) {
                max_temp = t;
            }
        }
    }

    if (valid_count == 0) {
        return result;
    }

    float scene_mean = sum_temp / (float)valid_count;
    result.peak_temp = max_temp;

    // Schmitt-trigger hysteresis using max(floor, scene_mean + delta)
    float rel_thresh = scene_mean + (was_detected ? IRON_DETECT_DELTA_OFF_C : IRON_DETECT_DELTA_ON_C);
    float floor_thresh = was_detected ? IRON_DETECT_FLOOR_OFF_C : IRON_DETECT_FLOOR_ON_C;
    float detect_thresh = (rel_thresh > floor_thresh) ? rel_thresh : floor_thresh;

    if (max_temp < detect_thresh) {
        return result;
    }

    float cutoff = max_temp - IRON_PEAK_WINDOW_C;
    float min_cutoff = scene_mean + 20.0f;
    if (min_cutoff < IRON_PIXEL_MIN_C) {
        min_cutoff = IRON_PIXEL_MIN_C;
    }
    if (cutoff < min_cutoff) {
        cutoff = min_cutoff;
    }

    float sum_w = 0.0f;
    float sum_wx = 0.0f;
    float sum_wy = 0.0f;

    for (int row = 0; row < MLX90640_LINE_NUM; row++) {
        int row_offset = row * MLX90640_COLUMN_NUM;
        for (int col = 0; col < MLX90640_COLUMN_NUM; col++) {
            float t = temps[row_offset + col];
            if (!isnan(t) && t > cutoff) {
                float w = t - cutoff;
                sum_w  += w;
                sum_wx += w * (float)col;
                sum_wy += w * (float)row;
            }
        }
    }

    if (sum_w > 0.0f) {
        float raw_x = sum_wx / sum_w;
        float raw_y = sum_wy / sum_w;

        if (was_detected) {
            result.x = prev_x + CENTROID_EMA_ALPHA * (raw_x - prev_x);
            result.y = prev_y + CENTROID_EMA_ALPHA * (raw_y - prev_y);
        } else {
            result.x = raw_x;
            result.y = raw_y;
        }
        result.iron_detected = true;
    }

    return result;
}

static bool mlx_configure_sensor(void) {
    if (MLX90640_DumpEE(MLX90640_ADDR, ee_data) != MLX90640_NO_ERROR) {
        return false;
    }
    // ExtractParameters returns negative warnings for >4/adjacent bad pixels; non-fatal
    (void)MLX90640_ExtractParameters(ee_data, &mlx_params);

    if (MLX90640_SetChessMode(MLX90640_ADDR) != MLX90640_NO_ERROR) {
        return false;
    }
    if (MLX90640_SetRefreshRate(MLX90640_ADDR, MLX_REFRESH_RATE_8HZ) != MLX90640_NO_ERROR) {
        return false;
    }
    if (MLX90640_SynchFrame(MLX90640_ADDR) != MLX90640_NO_ERROR) {
        return false;
    }
    return true;
}

static void core1_vision_loop(void) {
    MLX90640_I2CInit();

    while (!mlx_configure_sensor()) {
        sleep_ms(50);
    }

    uint8_t subpages_seen = 0;
    uint32_t frame_counter = 0;
    int consecutive_errors = 0;
    IronTarget prev = {0};

    while (1) {
        int subpage = MLX90640_GetFrameData(MLX90640_ADDR, frame_data);
        if (subpage < 0) {
            consecutive_errors++;
            if (consecutive_errors >= MLX_MAX_CONSECUTIVE_ERRORS) {
                prev.iron_detected = false;
                subpages_seen = 0;

                critical_section_enter_blocking(&target_lock);
                latest_target.iron_detected = false;
                latest_target.sensor_fault = true;
                critical_section_exit(&target_lock);
            }
            sleep_ms(10);
            continue;
        }

        consecutive_errors = 0;

        float ta = MLX90640_GetTa(frame_data, &mlx_params);
        float tr = ta - MLX_TA_SHIFT_C;
        MLX90640_CalculateTo(frame_data, &mlx_params, MLX_EMISSIVITY, tr, temp_map);

        // Require a fresh subpage 0 + subpage 1 pair to prevent motion ghosting
        subpages_seen |= (uint8_t)(1u << (subpage & 1));
        if (subpages_seen != 0x3u) {
            continue;
        }
        subpages_seen = 0;

        int mode = (frame_data[832] & MLX90640_CTRL_MEAS_MODE_MASK) >> MLX90640_CTRL_MEAS_MODE_SHIFT;
        MLX90640_BadPixelsCorrection(mlx_params.brokenPixels, temp_map, mode, &mlx_params);
        MLX90640_BadPixelsCorrection(mlx_params.outlierPixels, temp_map, mode, &mlx_params);

        frame_counter++;
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        IronTarget next = compute_centroid(temp_map, prev.iron_detected, prev.x, prev.y, frame_counter, now_ms);
        prev = next;

        critical_section_enter_blocking(&target_lock);
        latest_target = next;
        has_valid_frame = true;
        critical_section_exit(&target_lock);
    }
}

void vision_start(void) {
    if (vision_started) {
        return;
    }
    critical_section_init(&target_lock);
    vision_started = true;
    multicore_launch_core1_with_stack(core1_vision_loop, core1_stack, sizeof(core1_stack));
}

bool vision_get_target(IronTarget *out) {
    if (!out || !vision_started) {
        return false;
    }

    critical_section_enter_blocking(&target_lock);
    bool valid = has_valid_frame;
    if (valid) {
        *out = latest_target;
    }
    critical_section_exit(&target_lock);

    return valid;
}