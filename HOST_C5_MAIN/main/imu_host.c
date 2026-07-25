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

    /* 2) Get I2C bus handle from board_manager */
    i2c_master_bus_handle_t master_handle = NULL;
    esp_err_t bm_ret = esp_board_manager_get_periph_handle("i2c_master",
                                                            (void **)&master_handle);
    if (bm_ret != ESP_OK || master_handle == NULL) {
        ESP_LOGE("IMU", "Failed to get I2C handle from board_manager: %s",
                 esp_err_to_name(bm_ret));
        return false;
    }
    ESP_LOGI("IMU", "Got I2C master handle from board_manager");

    /* 3) Probe BMI270 directly via master handle */
    {
        i2c_device_config_t probe_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = 0x68,
            .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        };
        i2c_master_dev_handle_t probe_dev = NULL;
        esp_err_t pr = i2c_master_bus_add_device(master_handle, &probe_cfg, &probe_dev);
        ESP_LOGI("IMU", "Probe add_device: %s", esp_err_to_name(pr));
        if (pr == ESP_OK && probe_dev) {
            uint8_t chip_id = 0;
            uint8_t reg = 0x00;
            pr = i2c_master_transmit_receive(probe_dev, &reg, 1, &chip_id, 1, 200);
            ESP_LOGI("IMU", "BMI270 chip_id=0x%02x (%s)", chip_id, esp_err_to_name(pr));
            i2c_master_bus_rm_device(probe_dev);
        }
    }

    /* 4) Create i2c_bus handle — V2 reuses existing bus via i2c_master_get_bus_handle */
    s_bus = i2c_bus_create(I2C_NUM_0, &(i2c_config_t){
        .mode = I2C_MODE_MASTER,
        .sda_io_num = 2,
        .scl_io_num = 3,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    });
    if (!s_bus) {
        ESP_LOGE("IMU", "i2c_bus_create failed");
        return false;
    }
    ESP_LOGI("IMU", "I2C bus handle ready");

    /* 5) BMI270 sensor create — retry */
    esp_err_t ret = ESP_FAIL;
    for (int attempt = 0; attempt < 3; attempt++) {
        if (attempt > 0) {
            ESP_LOGW("IMU", "BMI270 retry %d/3...", attempt);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        ret = bmi270_sensor_create(s_bus, &s_handle, bmi270_config_file, 0);
        if (ret == ESP_OK && s_handle) break;
        ESP_LOGW("IMU", "BMI270 attempt %d: %s", attempt + 1, esp_err_to_name(ret));
    }
    if (ret != ESP_OK || !s_handle) {
        ESP_LOGE("IMU", "BMI270 create failed after 3 attempts");
        return false;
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
    config[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
    config[1].cfg.gyr.noise_perf  = BMI2_PERF_OPT_MODE;

    bmi2_set_sensor_config(config, 2, s_handle);

    /* 7) Enable accel + gyro */
    uint8_t sensor_list[] = { BMI2_ACCEL, BMI2_GYRO };
    bmi2_sensor_enable(sensor_list, 2, s_handle);

    ESP_LOGI("IMU", "BMI270 configured: accel ±2g 200Hz, gyro ±2000dps 200Hz");
    return true;
}

bool imu_host_read(imu_fused_t *out)
{
    if (!s_handle) return false;

    struct bmi2_sens_data sensor_data;
    esp_err_t ret = ESP_FAIL;
    for (int i = 0; i < 3; i++) {
        ret = bmi2_get_sensor_data(&sensor_data, s_handle);
        if (ret == ESP_OK) break;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (ret != ESP_OK) return false;

    out->ax = (float)sensor_data.acc.x * ACC_SCALE;
    out->ay = (float)sensor_data.acc.y * ACC_SCALE;
    out->az = (float)sensor_data.acc.z * ACC_SCALE;
    out->gx = (float)sensor_data.gyr.x * GYRO_SCALE;
    out->gy = (float)sensor_data.gyr.y * GYRO_SCALE;
    out->gz = (float)sensor_data.gyr.z * GYRO_SCALE;
    out->roll  = 0;
    out->pitch = 0;
    out->yaw   = 0;
    out->grav_x = 0;
    out->grav_y = 0;
    out->grav_z = 0;

    return true;
}

i2c_bus_handle_t imu_host_get_i2c_bus(void)
{
    return s_bus;
}
