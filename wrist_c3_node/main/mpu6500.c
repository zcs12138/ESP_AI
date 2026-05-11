#include "mpu6500.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include <math.h>

#define I2C_MASTER_NUM I2C_NUM_0
#define SDA_PIN 8
#define SCL_PIN 9
#define MPU_ADDR 0x68

#define REG_PWR_MGMT_1  0x6B
#define REG_ACCEL_XOUT_H 0x3B
#define REG_GYRO_XOUT_H  0x43

static SemaphoreHandle_t s_i2c_mutex = NULL;

static void i2c_init_mpu(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 400000,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
    s_i2c_mutex = xSemaphoreCreateMutex();
}

static esp_err_t mpu_write(uint8_t reg, uint8_t data)
{
    xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    xSemaphoreGive(s_i2c_mutex);
    return err;
}

static esp_err_t mpu_read_bytes(uint8_t reg, uint8_t *buf, uint8_t len)
{
    xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU_ADDR << 1) | I2C_MASTER_READ, true);
    for (uint8_t i = 0; i < len; i++) {
        i2c_master_read(cmd, &buf[i], 1, i < len - 1 ? I2C_MASTER_ACK : I2C_MASTER_NACK);
    }
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    xSemaphoreGive(s_i2c_mutex);
    return err;
}

esp_err_t mpu6500_init(void)
{
    i2c_init_mpu();
    vTaskDelay(pdMS_TO_TICKS(100));
    return mpu_write(REG_PWR_MGMT_1, 0x00);
}

static int16_t make_int16(uint8_t h, uint8_t l)
{
    return (int16_t)((h << 8) | l);
}

esp_err_t mpu6500_read(float *ax, float *ay, float *az,
                       float *gx, float *gy, float *gz)
{
    uint8_t data[14];
    if (mpu_read_bytes(REG_ACCEL_XOUT_H, data, 14) != ESP_OK)
        return ESP_FAIL;

    *ax = make_int16(data[0],  data[1])  / 16384.0f;
    *ay = make_int16(data[2],  data[3])  / 16384.0f;
    *az = make_int16(data[4],  data[5])  / 16384.0f;
    *gx = make_int16(data[8],  data[9])  / 131.0f;
    *gy = make_int16(data[10], data[11]) / 131.0f;
    *gz = make_int16(data[12], data[13]) / 131.0f;

    return ESP_OK;
}
