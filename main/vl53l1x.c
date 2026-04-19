#include "vl53l1x.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/ets_sys.h"

// Register definitions are adapted from ST's VL53L1X API register map.

#define VL53L1X_TIMING_GUARD_US 4528U
#define VL53L1X_TARGET_RATE     0x0A00U

#define REG_SOFT_RESET                                   0x0000
#define REG_OSC_MEASURED__FAST_OSC__FREQUENCY            0x0006
#define REG_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND        0x0008
#define REG_VHV_CONFIG__INIT                             0x000B
#define REG_ALGO__PART_TO_PART_RANGE_OFFSET_MM           0x001E
#define REG_MM_CONFIG__OUTER_OFFSET_MM                   0x0022
#define REG_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS           0x0024
#define REG_PAD_I2C_HV__EXTSUP_CONFIG                    0x002E
#define REG_GPIO__TIO_HV_STATUS                          0x0031
#define REG_SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS    0x0036
#define REG_SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS  0x0037
#define REG_ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM 0x0039
#define REG_ALGO__RANGE_IGNORE_VALID_HEIGHT_MM           0x003E
#define REG_ALGO__RANGE_MIN_CLIP                         0x003F
#define REG_ALGO__CONSISTENCY_CHECK__TOLERANCE           0x0040
#define REG_CAL_CONFIG__VCSEL_START                      0x0047
#define REG_PHASECAL_CONFIG__TIMEOUT_MACROP              0x004B
#define REG_PHASECAL_CONFIG__OVERRIDE                    0x004D
#define REG_DSS_CONFIG__ROI_MODE_CONTROL                 0x004F
#define REG_SYSTEM__THRESH_RATE_HIGH                     0x0050
#define REG_SYSTEM__THRESH_RATE_LOW                      0x0052
#define REG_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT    0x0054
#define REG_DSS_CONFIG__APERTURE_ATTENUATION             0x0057
#define REG_MM_CONFIG__TIMEOUT_MACROP_A                  0x005A
#define REG_MM_CONFIG__TIMEOUT_MACROP_B                  0x005C
#define REG_RANGE_CONFIG__TIMEOUT_MACROP_A               0x005E
#define REG_RANGE_CONFIG__VCSEL_PERIOD_A                 0x0060
#define REG_RANGE_CONFIG__TIMEOUT_MACROP_B               0x0061
#define REG_RANGE_CONFIG__VCSEL_PERIOD_B                 0x0063
#define REG_RANGE_CONFIG__SIGMA_THRESH                   0x0064
#define REG_RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS  0x0066
#define REG_RANGE_CONFIG__VALID_PHASE_HIGH               0x0069
#define REG_SYSTEM__INTERMEASUREMENT_PERIOD              0x006C
#define REG_SYSTEM__GROUPED_PARAMETER_HOLD_0             0x0071
#define REG_SYSTEM__SEED_CONFIG                          0x0077
#define REG_SD_CONFIG__WOI_SD0                           0x0078
#define REG_SD_CONFIG__WOI_SD1                           0x0079
#define REG_SD_CONFIG__INITIAL_PHASE_SD0                 0x007A
#define REG_SD_CONFIG__INITIAL_PHASE_SD1                 0x007B
#define REG_SYSTEM__GROUPED_PARAMETER_HOLD_1             0x007C
#define REG_SD_CONFIG__QUANTIFIER                        0x007E
#define REG_SYSTEM__SEQUENCE_CONFIG                      0x0081
#define REG_SYSTEM__GROUPED_PARAMETER_HOLD               0x0082
#define REG_SYSTEM__INTERRUPT_CLEAR                      0x0086
#define REG_SYSTEM__MODE_START                           0x0087
#define REG_RESULT__RANGE_STATUS                         0x0089
#define REG_PHASECAL_RESULT__VCSEL_START                 0x00D8
#define REG_RESULT__OSC_CALIBRATE_VAL                    0x00DE
#define REG_FIRMWARE__SYSTEM_STATUS                      0x00E5
#define REG_IDENTIFICATION__MODEL_ID                     0x010F

typedef struct {
    uint8_t range_status;
    uint8_t stream_count;
    uint16_t dss_actual_effective_spads_sd0;
    uint16_t ambient_count_rate_mcps_sd0;
    uint16_t final_crosstalk_corrected_range_mm_sd0;
    uint16_t peak_signal_count_rate_crosstalk_corrected_mcps_sd0;
} vl53l1x_result_buffer_t;

static esp_err_t vl53l1x_write_reg8(vl53l1x_dev_t *dev, uint16_t reg, uint8_t value)
{
    uint8_t buf[3] = { (uint8_t)(reg >> 8), (uint8_t)reg, value };
    return i2c_master_transmit(dev->i2c_dev, buf, sizeof(buf), VL53L1X_DEFAULT_TIMEOUT);
}

static esp_err_t vl53l1x_write_reg16(vl53l1x_dev_t *dev, uint16_t reg, uint16_t value)
{
    uint8_t buf[4] = {
        (uint8_t)(reg >> 8),
        (uint8_t)reg,
        (uint8_t)(value >> 8),
        (uint8_t)value,
    };
    return i2c_master_transmit(dev->i2c_dev, buf, sizeof(buf), VL53L1X_DEFAULT_TIMEOUT);
}

static esp_err_t vl53l1x_write_reg32(vl53l1x_dev_t *dev, uint16_t reg, uint32_t value)
{
    uint8_t buf[6] = {
        (uint8_t)(reg >> 8),
        (uint8_t)reg,
        (uint8_t)(value >> 24),
        (uint8_t)(value >> 16),
        (uint8_t)(value >> 8),
        (uint8_t)value,
    };
    return i2c_master_transmit(dev->i2c_dev, buf, sizeof(buf), VL53L1X_DEFAULT_TIMEOUT);
}

static esp_err_t vl53l1x_read_block(vl53l1x_dev_t *dev, uint16_t reg, uint8_t *data, size_t len)
{
    uint8_t addr[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };
    return i2c_master_transmit_receive(dev->i2c_dev, addr, sizeof(addr), data, len, VL53L1X_DEFAULT_TIMEOUT);
}

static esp_err_t vl53l1x_read_reg8(vl53l1x_dev_t *dev, uint16_t reg, uint8_t *value)
{
    return vl53l1x_read_block(dev, reg, value, 1);
}

static esp_err_t vl53l1x_read_reg16(vl53l1x_dev_t *dev, uint16_t reg, uint16_t *value)
{
    uint8_t buf[2];
    esp_err_t ret = vl53l1x_read_block(dev, reg, buf, sizeof(buf));
    if (ret != ESP_OK) {
        return ret;
    }
    *value = ((uint16_t)buf[0] << 8) | buf[1];
    return ESP_OK;
}

static uint16_t vl53l1x_encode_timeout(uint32_t timeout_mclks)
{
    uint32_t ls_byte = 0;
    uint16_t ms_byte = 0;

    if (timeout_mclks == 0) {
        return 0;
    }

    ls_byte = timeout_mclks - 1;
    while ((ls_byte & 0xFFFFFF00U) != 0U) {
        ls_byte >>= 1;
        ms_byte++;
    }

    return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFFU));
}

static uint32_t vl53l1x_decode_timeout(uint16_t reg_val)
{
    return ((uint32_t)(reg_val & 0x00FFU) << (reg_val >> 8)) + 1U;
}

static uint32_t vl53l1x_timeout_mclks_to_us(uint32_t timeout_mclks, uint32_t macro_period_us)
{
    return (uint32_t)((((uint64_t)timeout_mclks * macro_period_us) + 0x800U) >> 12);
}

static uint32_t vl53l1x_timeout_us_to_mclks(uint32_t timeout_us, uint32_t macro_period_us)
{
    return (((timeout_us << 12) + (macro_period_us >> 1)) / macro_period_us);
}

static uint32_t vl53l1x_calc_macro_period_us(vl53l1x_dev_t *dev, uint8_t vcsel_period)
{
    uint32_t pll_period_us = ((uint32_t)1U << 30) / dev->fast_osc_frequency;
    uint8_t vcsel_period_pclks = (uint8_t)((vcsel_period + 1U) << 1);

    uint32_t macro_period_us = 2304U * pll_period_us;
    macro_period_us >>= 6;
    macro_period_us *= vcsel_period_pclks;
    macro_period_us >>= 6;

    return macro_period_us;
}

static float vl53l1x_count_rate_fixed_to_float(uint16_t count_rate_fixed)
{
    return (float)count_rate_fixed / 128.0f;
}

static esp_err_t vl53l1x_get_measurement_timing_budget_us(vl53l1x_dev_t *dev, uint32_t *budget_us)
{
    uint8_t vcsel_period = 0;
    uint16_t timeout_reg = 0;

    esp_err_t ret = vl53l1x_read_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_A, &vcsel_period);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_read_reg16(dev, REG_RANGE_CONFIG__TIMEOUT_MACROP_A, &timeout_reg);
    if (ret != ESP_OK) {
        return ret;
    }

    uint32_t macro_period_us = vl53l1x_calc_macro_period_us(dev, vcsel_period);
    uint32_t range_timeout_us =
        vl53l1x_timeout_mclks_to_us(vl53l1x_decode_timeout(timeout_reg), macro_period_us);

    *budget_us = (2U * range_timeout_us) + VL53L1X_TIMING_GUARD_US;
    return ESP_OK;
}

static esp_err_t vl53l1x_setup_manual_calibration(vl53l1x_dev_t *dev)
{
    esp_err_t ret = vl53l1x_read_reg8(dev, REG_VHV_CONFIG__INIT, &dev->saved_vhv_init);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_read_reg8(dev, REG_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND, &dev->saved_vhv_timeout);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_write_reg8(dev, REG_VHV_CONFIG__INIT, dev->saved_vhv_init & 0x7FU);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_write_reg8(
        dev,
        REG_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND,
        (uint8_t)((dev->saved_vhv_timeout & 0x03U) + (3U << 2)));
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_write_reg8(dev, REG_PHASECAL_CONFIG__OVERRIDE, 0x01);
    if (ret != ESP_OK) {
        return ret;
    }

    uint8_t vcsel_start = 0;
    ret = vl53l1x_read_reg8(dev, REG_PHASECAL_RESULT__VCSEL_START, &vcsel_start);
    if (ret != ESP_OK) {
        return ret;
    }

    return vl53l1x_write_reg8(dev, REG_CAL_CONFIG__VCSEL_START, vcsel_start);
}

static esp_err_t vl53l1x_read_results(vl53l1x_dev_t *dev, vl53l1x_result_buffer_t *results)
{
    uint8_t buf[17];
    esp_err_t ret = vl53l1x_read_block(dev, REG_RESULT__RANGE_STATUS, buf, sizeof(buf));
    if (ret != ESP_OK) {
        return ret;
    }

    results->range_status = buf[0];
    results->stream_count = buf[2];
    results->dss_actual_effective_spads_sd0 = ((uint16_t)buf[3] << 8) | buf[4];
    results->ambient_count_rate_mcps_sd0 = ((uint16_t)buf[7] << 8) | buf[8];
    results->final_crosstalk_corrected_range_mm_sd0 = ((uint16_t)buf[13] << 8) | buf[14];
    results->peak_signal_count_rate_crosstalk_corrected_mcps_sd0 = ((uint16_t)buf[15] << 8) | buf[16];

    return ESP_OK;
}

static esp_err_t vl53l1x_update_dss(vl53l1x_dev_t *dev, const vl53l1x_result_buffer_t *results)
{
    uint16_t spad_count = results->dss_actual_effective_spads_sd0;

    if (spad_count != 0U) {
        uint32_t total_rate_per_spad =
            (uint32_t)results->peak_signal_count_rate_crosstalk_corrected_mcps_sd0 +
            results->ambient_count_rate_mcps_sd0;

        if (total_rate_per_spad > 0xFFFFU) {
            total_rate_per_spad = 0xFFFFU;
        }

        total_rate_per_spad <<= 16;
        total_rate_per_spad /= spad_count;

        if (total_rate_per_spad != 0U) {
            uint32_t required_spads = ((uint32_t)VL53L1X_TARGET_RATE << 16) / total_rate_per_spad;
            if (required_spads > 0xFFFFU) {
                required_spads = 0xFFFFU;
            }
            return vl53l1x_write_reg16(
                dev,
                REG_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT,
                (uint16_t)required_spads);
        }
    }

    return vl53l1x_write_reg16(dev, REG_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 0x8000);
}

static void vl53l1x_fill_ranging_data(
    const vl53l1x_result_buffer_t *results,
    vl53l1x_ranging_data_t *data)
{
    uint16_t raw_range = results->final_crosstalk_corrected_range_mm_sd0;
    data->range_mm = (uint16_t)((((uint32_t)raw_range * 2011U) + 0x0400U) / 0x0800U);
    data->stream_count = results->stream_count;

    switch (results->range_status) {
        case 17:
        case 2:
        case 1:
        case 3:
            data->status = VL53L1X_RANGE_HARDWARE_FAIL;
            break;
        case 13:
            data->status = VL53L1X_RANGE_MIN_RANGE_FAIL;
            break;
        case 18:
            data->status = VL53L1X_RANGE_SYNCHRONIZATION_INT;
            break;
        case 5:
            data->status = VL53L1X_RANGE_OUT_OF_BOUNDS;
            break;
        case 4:
            data->status = VL53L1X_RANGE_SIGNAL_FAIL;
            break;
        case 6:
            data->status = VL53L1X_RANGE_SIGMA_FAIL;
            break;
        case 7:
            data->status = VL53L1X_RANGE_WRAP_TARGET_FAIL;
            break;
        case 12:
            data->status = VL53L1X_RANGE_XTALK_SIGNAL_FAIL;
            break;
        case 8:
            data->status = VL53L1X_RANGE_VALID_MIN_CLIPPED;
            break;
        case 9:
            data->status = (results->stream_count == 0U)
                               ? VL53L1X_RANGE_VALID_NO_WRAP_CHECK
                               : VL53L1X_RANGE_VALID;
            break;
        default:
            data->status = VL53L1X_RANGE_NONE;
            break;
    }

    data->peak_signal_mcps =
        vl53l1x_count_rate_fixed_to_float(results->peak_signal_count_rate_crosstalk_corrected_mcps_sd0);
    data->ambient_mcps = vl53l1x_count_rate_fixed_to_float(results->ambient_count_rate_mcps_sd0);
}

esp_err_t vl53l1x_attach(vl53l1x_dev_t *dev, i2c_master_bus_handle_t bus, uint32_t scl_speed_hz)
{
    if (dev == NULL || bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(dev, 0, sizeof(*dev));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L1X_I2C_ADDR,
        .scl_speed_hz = scl_speed_hz,
    };

    return i2c_master_bus_add_device(bus, &dev_cfg, &dev->i2c_dev);
}

esp_err_t vl53l1x_set_measurement_timing_budget_us(vl53l1x_dev_t *dev, uint32_t budget_us)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (budget_us <= VL53L1X_TIMING_GUARD_US) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t range_timeout_us = budget_us - VL53L1X_TIMING_GUARD_US;
    if (range_timeout_us > 1100000U) {
        return ESP_ERR_INVALID_ARG;
    }
    range_timeout_us /= 2U;

    uint8_t vcsel_a = 0;
    uint8_t vcsel_b = 0;
    esp_err_t ret = vl53l1x_read_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_A, &vcsel_a);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_read_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_B, &vcsel_b);
    if (ret != ESP_OK) {
        return ret;
    }

    uint32_t macro_period_us = vl53l1x_calc_macro_period_us(dev, vcsel_a);
    uint32_t phasecal_timeout_mclks = vl53l1x_timeout_us_to_mclks(1000U, macro_period_us);
    if (phasecal_timeout_mclks > 0xFFU) {
        phasecal_timeout_mclks = 0xFFU;
    }

    ret = vl53l1x_write_reg8(dev, REG_PHASECAL_CONFIG__TIMEOUT_MACROP, (uint8_t)phasecal_timeout_mclks);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_write_reg16(
        dev,
        REG_MM_CONFIG__TIMEOUT_MACROP_A,
        vl53l1x_encode_timeout(vl53l1x_timeout_us_to_mclks(1U, macro_period_us)));
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_write_reg16(
        dev,
        REG_RANGE_CONFIG__TIMEOUT_MACROP_A,
        vl53l1x_encode_timeout(vl53l1x_timeout_us_to_mclks(range_timeout_us, macro_period_us)));
    if (ret != ESP_OK) {
        return ret;
    }

    macro_period_us = vl53l1x_calc_macro_period_us(dev, vcsel_b);

    ret = vl53l1x_write_reg16(
        dev,
        REG_MM_CONFIG__TIMEOUT_MACROP_B,
        vl53l1x_encode_timeout(vl53l1x_timeout_us_to_mclks(1U, macro_period_us)));
    if (ret != ESP_OK) {
        return ret;
    }

    return vl53l1x_write_reg16(
        dev,
        REG_RANGE_CONFIG__TIMEOUT_MACROP_B,
        vl53l1x_encode_timeout(vl53l1x_timeout_us_to_mclks(range_timeout_us, macro_period_us)));
}

esp_err_t vl53l1x_set_distance_mode(vl53l1x_dev_t *dev, vl53l1x_distance_mode_t mode)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t budget_us = 0;
    esp_err_t ret = vl53l1x_get_measurement_timing_budget_us(dev, &budget_us);
    if (ret != ESP_OK) {
        return ret;
    }

    switch (mode) {
        case VL53L1X_DISTANCE_SHORT:
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_A, 0x07);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_B, 0x05);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VALID_PHASE_HIGH, 0x38);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__WOI_SD0, 0x07);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__WOI_SD1, 0x05);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__INITIAL_PHASE_SD0, 6);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__INITIAL_PHASE_SD1, 6);
            break;

        case VL53L1X_DISTANCE_MEDIUM:
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_A, 0x0B);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_B, 0x09);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VALID_PHASE_HIGH, 0x78);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__WOI_SD0, 0x0B);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__WOI_SD1, 0x09);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__INITIAL_PHASE_SD0, 10);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__INITIAL_PHASE_SD1, 10);
            break;

        case VL53L1X_DISTANCE_LONG:
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_A, 0x0F);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VCSEL_PERIOD_B, 0x0D);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_RANGE_CONFIG__VALID_PHASE_HIGH, 0xB8);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__WOI_SD0, 0x0F);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__WOI_SD1, 0x0D);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__INITIAL_PHASE_SD0, 14);
            if (ret != ESP_OK) {
                return ret;
            }
            ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__INITIAL_PHASE_SD1, 14);
            break;

        default:
            return ESP_ERR_INVALID_ARG;
    }

    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_set_measurement_timing_budget_us(dev, budget_us);
    if (ret != ESP_OK) {
        return ret;
    }

    dev->distance_mode = mode;
    return ESP_OK;
}

esp_err_t vl53l1x_init(vl53l1x_dev_t *dev, bool io_2v8)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t model_id = 0;
    esp_err_t ret = vl53l1x_read_reg16(dev, REG_IDENTIFICATION__MODEL_ID, &model_id);
    if (ret != ESP_OK) {
        return ret;
    }
    if (model_id != VL53L1X_MODEL_ID) {
        return ESP_ERR_NOT_FOUND;
    }

    ret = vl53l1x_write_reg8(dev, REG_SOFT_RESET, 0x00);
    if (ret != ESP_OK) {
        return ret;
    }
    ets_delay_us(100);

    ret = vl53l1x_write_reg8(dev, REG_SOFT_RESET, 0x01);
    if (ret != ESP_OK) {
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(2));

    uint8_t fw_status = 0;
    TickType_t start_ticks = xTaskGetTickCount();
    do {
        ret = vl53l1x_read_reg8(dev, REG_FIRMWARE__SYSTEM_STATUS, &fw_status);
        if (ret == ESP_OK && (fw_status & 0x01U) != 0U) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    } while ((xTaskGetTickCount() - start_ticks) < pdMS_TO_TICKS(100));

    if (ret != ESP_OK) {
        return ret;
    }
    if ((fw_status & 0x01U) == 0U) {
        return ESP_ERR_TIMEOUT;
    }

    if (io_2v8) {
        uint8_t extsup_cfg = 0;
        ret = vl53l1x_read_reg8(dev, REG_PAD_I2C_HV__EXTSUP_CONFIG, &extsup_cfg);
        if (ret != ESP_OK) {
            return ret;
        }
        ret = vl53l1x_write_reg8(dev, REG_PAD_I2C_HV__EXTSUP_CONFIG, extsup_cfg | 0x01U);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    ret = vl53l1x_read_reg16(dev, REG_OSC_MEASURED__FAST_OSC__FREQUENCY, &dev->fast_osc_frequency);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_read_reg16(dev, REG_RESULT__OSC_CALIBRATE_VAL, &dev->osc_calibrate_val);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_write_reg16(dev, REG_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS, VL53L1X_TARGET_RATE);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_GPIO__TIO_HV_STATUS, 0x02);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS, 8);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS, 16);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM, 0x01);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_ALGO__RANGE_IGNORE_VALID_HEIGHT_MM, 0xFF);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_ALGO__RANGE_MIN_CLIP, 0x00);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_ALGO__CONSISTENCY_CHECK__TOLERANCE, 0x02);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg16(dev, REG_SYSTEM__THRESH_RATE_HIGH, 0x0000);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg16(dev, REG_SYSTEM__THRESH_RATE_LOW, 0x0000);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_DSS_CONFIG__APERTURE_ATTENUATION, 0x38);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg16(dev, REG_RANGE_CONFIG__SIGMA_THRESH, 360);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg16(dev, REG_RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS, 192);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_SYSTEM__GROUPED_PARAMETER_HOLD_0, 0x01);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_SYSTEM__GROUPED_PARAMETER_HOLD_1, 0x01);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_SD_CONFIG__QUANTIFIER, 0x02);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_SYSTEM__GROUPED_PARAMETER_HOLD, 0x00);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_SYSTEM__SEED_CONFIG, 0x01);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_SYSTEM__SEQUENCE_CONFIG, 0x8B);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg16(dev, REG_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, (uint16_t)(200U << 8));
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg8(dev, REG_DSS_CONFIG__ROI_MODE_CONTROL, 0x02);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_set_distance_mode(dev, VL53L1X_DISTANCE_LONG);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_set_measurement_timing_budget_us(dev, 50000U);
    if (ret != ESP_OK) {
        return ret;
    }

    uint16_t outer_offset = 0;
    ret = vl53l1x_read_reg16(dev, REG_MM_CONFIG__OUTER_OFFSET_MM, &outer_offset);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = vl53l1x_write_reg16(dev, REG_ALGO__PART_TO_PART_RANGE_OFFSET_MM, (uint16_t)(outer_offset * 4U));
    if (ret != ESP_OK) {
        return ret;
    }

    dev->calibrated = false;
    return ESP_OK;
}

esp_err_t vl53l1x_start_continuous(vl53l1x_dev_t *dev, uint32_t period_ms)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = vl53l1x_write_reg32(
        dev,
        REG_SYSTEM__INTERMEASUREMENT_PERIOD,
        period_ms * (uint32_t)dev->osc_calibrate_val);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1x_write_reg8(dev, REG_SYSTEM__INTERRUPT_CLEAR, 0x01);
    if (ret != ESP_OK) {
        return ret;
    }

    return vl53l1x_write_reg8(dev, REG_SYSTEM__MODE_START, 0x40);
}

esp_err_t vl53l1x_stop_continuous(vl53l1x_dev_t *dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = vl53l1x_write_reg8(dev, REG_SYSTEM__MODE_START, 0x80);
    if (ret != ESP_OK) {
        return ret;
    }

    dev->calibrated = false;

    if (dev->saved_vhv_init != 0U) {
        ret = vl53l1x_write_reg8(dev, REG_VHV_CONFIG__INIT, dev->saved_vhv_init);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    if (dev->saved_vhv_timeout != 0U) {
        ret = vl53l1x_write_reg8(
            dev,
            REG_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND,
            dev->saved_vhv_timeout);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    return vl53l1x_write_reg8(dev, REG_PHASECAL_CONFIG__OVERRIDE, 0x00);
}

esp_err_t vl53l1x_data_ready(vl53l1x_dev_t *dev, bool *ready)
{
    if (dev == NULL || ready == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t status = 0;
    esp_err_t ret = vl53l1x_read_reg8(dev, REG_GPIO__TIO_HV_STATUS, &status);
    if (ret != ESP_OK) {
        return ret;
    }

    *ready = (status & 0x01U) == 0U;
    return ESP_OK;
}

esp_err_t vl53l1x_read(vl53l1x_dev_t *dev, vl53l1x_ranging_data_t *data)
{
    if (dev == NULL || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    vl53l1x_result_buffer_t results = { 0 };
    esp_err_t ret = vl53l1x_read_results(dev, &results);
    if (ret != ESP_OK) {
        return ret;
    }

    if (!dev->calibrated) {
        ret = vl53l1x_setup_manual_calibration(dev);
        if (ret != ESP_OK) {
            return ret;
        }
        dev->calibrated = true;
    }

    ret = vl53l1x_update_dss(dev, &results);
    if (ret != ESP_OK) {
        return ret;
    }

    vl53l1x_fill_ranging_data(&results, data);

    return vl53l1x_write_reg8(dev, REG_SYSTEM__INTERRUPT_CLEAR, 0x01);
}

const char *vl53l1x_range_status_string(vl53l1x_range_status_t status)
{
    switch (status) {
        case VL53L1X_RANGE_VALID:
            return "range valid";
        case VL53L1X_RANGE_SIGMA_FAIL:
            return "sigma fail";
        case VL53L1X_RANGE_SIGNAL_FAIL:
            return "signal fail";
        case VL53L1X_RANGE_VALID_MIN_CLIPPED:
            return "range valid, min clipped";
        case VL53L1X_RANGE_OUT_OF_BOUNDS:
            return "out of bounds";
        case VL53L1X_RANGE_HARDWARE_FAIL:
            return "hardware fail";
        case VL53L1X_RANGE_VALID_NO_WRAP_CHECK:
            return "valid, no wrap check";
        case VL53L1X_RANGE_WRAP_TARGET_FAIL:
            return "wrap target fail";
        case VL53L1X_RANGE_XTALK_SIGNAL_FAIL:
            return "xtalk signal fail";
        case VL53L1X_RANGE_SYNCHRONIZATION_INT:
            return "sync interrupt";
        case VL53L1X_RANGE_MIN_RANGE_FAIL:
            return "min range fail";
        case VL53L1X_RANGE_NONE:
        default:
            return "no update";
    }
}
