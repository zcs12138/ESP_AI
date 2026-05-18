#include "imu_host.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "i2c_bus.h"
#include "bmi270_api.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_board_manager.h"

#define I2C_MASTER_NUM      I2C_NUM_0
#define I2C_MASTER_FREQ_HZ  200000

static i2c_bus_handle_t  s_bus    = NULL;
static bmi270_handle_t   s_handle = NULL;

/* ±2g -> 16384 LSB/g;  ±2000dps -> 16.4 LSB/dps */
#define ACC_SCALE   (1.0f / 16384.0f)
#define GYRO_SCALE  (1.0f / 16.4f)

bool imu_host_init(void)
{
    /* 1) SDO pin LOW -> I2C addr 0x68 */
    gpio_set_direction(GPIO_NUM_9, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_9, 0);

    /* 2) Get I2C bus handle from board_manager (avoids double-init conflict) */
    i2c_master_bus_handle_t master_handle = NULL;
    esp_err_t bm_ret = esp_board_manager_get_periph_handle("i2c_master",
                                                            (void **)&master_handle);
    if (bm_ret != ESP_OK || master_handle == NULL) {
        ESP_LOGE("IMU", "Failed to get I2C handle from board_manager: %s",
                 esp_err_to_name(bm_ret));
        return false;
    }

    /* Wrap the master bus handle in an i2c_bus handle via the V2 reuse path.
     * The config fields are ignored when the bus already exists (V2 reuses
     * the board_manager's handle via i2c_master_get_bus_handle). */
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = 2,
        .scl_io_num = 3,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 200000,
    };
    s_bus = i2c_bus_create(I2C_MASTER_NUM, &conf);
    if (!s_bus) {
        ESP_LOGE("IMU", "i2c_bus_create failed");
        return false;
    }
    ESP_LOGI("IMU", "I2C bus ready");

    /* 3) BMI270 sensor create */
    esp_err_t ret = bmi270_sensor_create(s_bus, &s_handle,
                                         bmi270_config_file, 0);
    if (ret != ESP_OK || !s_handle) {
        ESP_LOGE("IMU", "BMI270 create failed: %s (err=0x%x)",
                 esp_err_to_name(ret), ret);
        /* Retry once after delay */
        vTaskDelay(pdMS_TO_TICKS(100));
        ret = bmi270_sensor_create(s_bus, &s_handle, bmi270_config_file, 0);
        if (ret != ESP_OK || !s_handle) {
            ESP_LOGE("IMU", "BMI270 retry also failed");
            return false;
        }
    }
    ESP_LOGI("IMU", "BMI270 created OK");

    /* 6) Configure accel ±2g 200Hz, gyro ±2000dps 200Hz */
    struct bmi2_sens_config config[2];
    config[0].type = BMI2_ACCEL;
    config[1].type = BMI2_GYRO;

    bmi2_get_sensor_config(config, 2, s_handle);

    config[0].cfg.acc.odr         = BMI2_ACC_ODR_200HZ;
    config[0].cfg.acc.range       = BMI2_ACC_RANGE_2G;
    config[0].cfg.acc.bwp         = BMI2_ACC_NORMAL_AVG4;
    config[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;

    config[1].cfg.gyr.odr         = BMI2_GYR_ODR_200HZ;
    config[1].cfg.gyr.range       = BMI2_GYR_RANGE_2000;
    config[1].cfg.gyr.bwp         = BMI2_GYR_NORMAL_MODE;
    config[1].cfg.gyr.noise_perf  = BMI2_POWER_OPT_MODE;
    config[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;

    bmi2_set_sensor_config(config, 2, s_handle);

    /* 7) Enable sensors */
    uint8_t sens_list[2] = { BMI2_ACCEL, BMI2_GYRO };
    bmi2_sensor_enable(sens_list, 2, s_handle);

    vTaskDelay(pdMS_TO_TICKS(100));

    /* 8) Put BMM350 magnetometer into suspend mode (we don't use it)
     *    BMM350 I2C addr = 0x14
     *    REG_CMD (0x7E) = 0x00 → suspend (lowest power) */
    {
        vTaskDelay(pdMS_TO_TICKS(10));
        i2c_bus_device_handle_t bmm_dev =
            i2c_bus_device_create(s_bus, 0x14, I2C_MASTER_FREQ_HZ);
        if (bmm_dev) {
            uint8_t suspend_cmd = 0x00;   /* BMM350_PMU_CMD_SUS */
            esp_err_t bmm_ret = i2c_bus_write_bytes(bmm_dev, 0x7E, 1, &suspend_cmd);
            if (bmm_ret != ESP_OK) {
                ESP_LOGE("IMU", "BMM350 suspend write failed: %s", esp_err_to_name(bmm_ret));
            } else {
                /* Readback verification */
                uint8_t readback = 0xFF;
                vTaskDelay(pdMS_TO_TICKS(5));
                if (i2c_bus_read_bytes(bmm_dev, 0x7E, 1, &readback) == ESP_OK) {
                    ESP_LOGI("IMU", "BMM350 CMD reg readback: 0x%02X (expect 0x00)", readback);
                } else {
                    ESP_LOGW("IMU", "BMM350 readback failed — device may not be present");
                }
            }
            i2c_bus_device_delete(&bmm_dev);
        } else {
            ESP_LOGW("IMU", "BMM350 I2C device create failed (addr 0x14)");
        }
    }

    return true;
}

i2c_bus_handle_t imu_host_get_i2c_bus(void)
{
    return s_bus;
}

bool imu_host_read(imu_fused_t *out)
{
    if (!s_handle) return false;

    struct bmi2_sens_data sensor_data = {0};
    if (bmi2_get_sensor_data(&sensor_data, s_handle) != BMI2_OK)
        return false;

    out->ax = sensor_data.acc.x * ACC_SCALE;
    out->ay = sensor_data.acc.y * ACC_SCALE;
    out->az = sensor_data.acc.z * ACC_SCALE;

    out->gx = sensor_data.gyr.x * GYRO_SCALE;
    out->gy = sensor_data.gyr.y * GYRO_SCALE;
    out->gz = sensor_data.gyr.z * GYRO_SCALE;

    out->roll  = 0.0f;
    out->pitch = 0.0f;
    out->yaw   = 0.0f;

    return true;
}
