#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "vl53l1x.h"

#define I2C_PORT              I2C_NUM_0
#define I2C_SDA_GPIO          GPIO_NUM_1
#define I2C_SCL_GPIO          GPIO_NUM_2
#define I2C_CLOCK_HZ          400000
#define VL53L1X_PERIOD_MS     100
#define VL53L1X_POLL_DELAY_MS 20

#define GPIO_OUTPUT_4         GPIO_NUM_4
#define GPIO_OUTPUT_5         GPIO_NUM_5
#define GPIO_OUTPUT_6         GPIO_NUM_6
#define GPIO_OUTPUT_7         GPIO_NUM_7

static const char *TAG = "vl53l1x_demo";

static void sensor_task(void *arg)
{
    (void)arg;

    i2c_master_bus_handle_t bus_handle = NULL;
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    vl53l1x_dev_t sensor;
    ESP_ERROR_CHECK(vl53l1x_attach(&sensor, bus_handle, I2C_CLOCK_HZ));
    ESP_ERROR_CHECK(vl53l1x_init(&sensor, true));
    ESP_ERROR_CHECK(vl53l1x_start_continuous(&sensor, VL53L1X_PERIOD_MS));

    ESP_LOGI(
        TAG,
        "VL53L1X started on I2C SDA=%d SCL=%d addr=0x%02X",
        I2C_SDA_GPIO,
        I2C_SCL_GPIO,
        VL53L1X_I2C_ADDR);

    while (true) {
        bool ready = false;
        esp_err_t ret = vl53l1x_data_ready(&sensor, &ready);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "data_ready failed: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        if (!ready) {
            vTaskDelay(pdMS_TO_TICKS(VL53L1X_POLL_DELAY_MS));
            continue;
        }

        vl53l1x_ranging_data_t data;
        ret = vl53l1x_read(&sensor, &data);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "read failed: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        ESP_LOGI(
            TAG,
            "distance=%u mm, status=%s, signal=%.2f MCPS, ambient=%.2f MCPS, stream=%u",
            data.range_mm,
            vl53l1x_range_status_string(data.status),
            data.peak_signal_mcps,
            data.ambient_mcps,
            data.stream_count);
        
        // 根据距离控制GPIO输出
        if (data.range_mm <= 1000) {
            // 距离小于等于1000mm，输出0110
            gpio_set_level(GPIO_OUTPUT_4, 0);
            gpio_set_level(GPIO_OUTPUT_5, 1);
            gpio_set_level(GPIO_OUTPUT_6, 1);
            gpio_set_level(GPIO_OUTPUT_7, 0);
        } else {
            // 距离大于1000mm，输出0000
            gpio_set_level(GPIO_OUTPUT_4, 0);
            gpio_set_level(GPIO_OUTPUT_5, 0);
            gpio_set_level(GPIO_OUTPUT_6, 0);
            gpio_set_level(GPIO_OUTPUT_7, 0);
        }
    }
}

static void init_gpio_outputs(void)
{
    // 配置GPIO 4-7为输出模式
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GPIO_OUTPUT_4) | (1ULL << GPIO_OUTPUT_5) | 
                        (1ULL << GPIO_OUTPUT_6) | (1ULL << GPIO_OUTPUT_7),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    
    // 初始化为0000
    gpio_set_level(GPIO_OUTPUT_4, 0);
    gpio_set_level(GPIO_OUTPUT_5, 0);
    gpio_set_level(GPIO_OUTPUT_6, 0);
    gpio_set_level(GPIO_OUTPUT_7, 0);
}

void app_main(void)
{
    init_gpio_outputs();
    xTaskCreate(sensor_task, "sensor_task", 4096, NULL, 5, NULL);
}