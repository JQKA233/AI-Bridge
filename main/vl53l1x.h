#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53L1X_I2C_ADDR        0x29
#define VL53L1X_MODEL_ID        0xEACC
#define VL53L1X_DEFAULT_TIMEOUT 100

typedef enum {
    VL53L1X_DISTANCE_SHORT = 0,
    VL53L1X_DISTANCE_MEDIUM,
    VL53L1X_DISTANCE_LONG,
} vl53l1x_distance_mode_t;

typedef enum {
    VL53L1X_RANGE_VALID = 0,
    VL53L1X_RANGE_SIGMA_FAIL = 1,
    VL53L1X_RANGE_SIGNAL_FAIL = 2,
    VL53L1X_RANGE_VALID_MIN_CLIPPED = 3,
    VL53L1X_RANGE_OUT_OF_BOUNDS = 4,
    VL53L1X_RANGE_HARDWARE_FAIL = 5,
    VL53L1X_RANGE_VALID_NO_WRAP_CHECK = 6,
    VL53L1X_RANGE_WRAP_TARGET_FAIL = 7,
    VL53L1X_RANGE_XTALK_SIGNAL_FAIL = 9,
    VL53L1X_RANGE_SYNCHRONIZATION_INT = 10,
    VL53L1X_RANGE_MIN_RANGE_FAIL = 13,
    VL53L1X_RANGE_NONE = 255,
} vl53l1x_range_status_t;

typedef struct {
    uint16_t range_mm;
    vl53l1x_range_status_t status;
    float peak_signal_mcps;
    float ambient_mcps;
    uint8_t stream_count;
} vl53l1x_ranging_data_t;

typedef struct {
    i2c_master_dev_handle_t i2c_dev;
    uint16_t fast_osc_frequency;
    uint16_t osc_calibrate_val;
    uint8_t saved_vhv_init;
    uint8_t saved_vhv_timeout;
    bool calibrated;
    vl53l1x_distance_mode_t distance_mode;
} vl53l1x_dev_t;

esp_err_t vl53l1x_attach(vl53l1x_dev_t *dev, i2c_master_bus_handle_t bus, uint32_t scl_speed_hz);
esp_err_t vl53l1x_init(vl53l1x_dev_t *dev, bool io_2v8);
esp_err_t vl53l1x_set_distance_mode(vl53l1x_dev_t *dev, vl53l1x_distance_mode_t mode);
esp_err_t vl53l1x_set_measurement_timing_budget_us(vl53l1x_dev_t *dev, uint32_t budget_us);
esp_err_t vl53l1x_start_continuous(vl53l1x_dev_t *dev, uint32_t period_ms);
esp_err_t vl53l1x_stop_continuous(vl53l1x_dev_t *dev);
esp_err_t vl53l1x_data_ready(vl53l1x_dev_t *dev, bool *ready);
esp_err_t vl53l1x_read(vl53l1x_dev_t *dev, vl53l1x_ranging_data_t *data);
const char *vl53l1x_range_status_string(vl53l1x_range_status_t status);

#ifdef __cplusplus
}
#endif
