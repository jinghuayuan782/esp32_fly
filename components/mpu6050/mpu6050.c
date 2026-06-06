#include "mpu6050.h"
#include <string.h>
#include "esp_log.h"

static const char *TAG = "MPU6050";
static uint8_t mpu6050_addr = MPU6050_ADDR;

esp_err_t mpu6050_init(i2c_port_t i2c_num) {
    uint8_t reg = MPU6050_REG_PWR_MGMT_1;
    uint8_t data = 0;
    uint8_t who_am_i;
    esp_err_t ret;
    
    uint8_t test_addrs[] = {MPU6050_ADDR, MPU6050_ADDR + 1};
    bool found = false;
    
    for (int i = 0; i < sizeof(test_addrs); i++) {
        ret = i2c_master_write_to_device(i2c_num, test_addrs[i], &reg, 1, pdMS_TO_TICKS(100));
        if (ret == ESP_OK) {
            mpu6050_addr = test_addrs[i];
            found = true;
            ESP_LOGI(TAG, "Found MPU6050 at address 0x%02X", mpu6050_addr);
            break;
        }
    }
    
    if (!found) {
        ESP_LOGE(TAG, "MPU6050 not found on I2C bus");
        return ESP_ERR_NOT_FOUND;
    }
    
    uint8_t write_buf[2] = {MPU6050_REG_PWR_MGMT_1, 0x00};
    ret = i2c_master_write_to_device(i2c_num, mpu6050_addr, write_buf, 2, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write PWR_MGMT_1 register");
        return ret;
    }
    
    vTaskDelay(pdMS_TO_TICKS(100));
    
    uint8_t whoami_reg = 0x75;
    ret = i2c_master_write_read_device(i2c_num, mpu6050_addr, &whoami_reg, 1, &who_am_i, 1, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I");
        return ret;
    }
    
    if (who_am_i != 0x68) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: expected 0x68, got 0x%02X", who_am_i);
        return ESP_ERR_INVALID_RESPONSE;
    }
    
    ESP_LOGI(TAG, "MPU6050 initialized successfully");
    return ESP_OK;
}

esp_err_t mpu6050_read_accel(i2c_port_t i2c_num, mpu6050_raw_data_t *data) {
    uint8_t reg = MPU6050_REG_ACCEL_XOUT_H;
    uint8_t buffer[6];
    esp_err_t ret;
    
    ret = i2c_master_write_to_device(i2c_num, mpu6050_addr, &reg, 1, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) return ret;
    
    ret = i2c_master_read_from_device(i2c_num, mpu6050_addr, buffer, 6, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) return ret;
    
    data->x = (buffer[0] << 8) | buffer[1];
    data->y = (buffer[2] << 8) | buffer[3];
    data->z = (buffer[4] << 8) | buffer[5];
    
    return ESP_OK;
}

esp_err_t mpu6050_read_gyro(i2c_port_t i2c_num, mpu6050_raw_data_t *data) {
    uint8_t reg = MPU6050_REG_GYRO_XOUT_H;
    uint8_t buffer[6];
    esp_err_t ret;
    
    ret = i2c_master_write_to_device(i2c_num, mpu6050_addr, &reg, 1, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) return ret;
    
    ret = i2c_master_read_from_device(i2c_num, mpu6050_addr, buffer, 6, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) return ret;
    
    data->x = (buffer[0] << 8) | buffer[1];
    data->y = (buffer[2] << 8) | buffer[3];
    data->z = (buffer[4] << 8) | buffer[5];
    
    return ESP_OK;
}

esp_err_t mpu6050_read_all(i2c_port_t i2c_num, mpu6050_raw_data_t *accel, mpu6050_raw_data_t *gyro, int16_t *temp) {
    uint8_t reg = MPU6050_REG_ACCEL_XOUT_H;
    uint8_t buffer[14];
    esp_err_t ret;
    
    ret = i2c_master_write_to_device(i2c_num, mpu6050_addr, &reg, 1, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) return ret;
    
    ret = i2c_master_read_from_device(i2c_num, mpu6050_addr, buffer, 14, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) return ret;
    
    accel->x = (buffer[0] << 8) | buffer[1];
    accel->y = (buffer[2] << 8) | buffer[3];
    accel->z = (buffer[4] << 8) | buffer[5];
    
    *temp = (buffer[6] << 8) | buffer[7];
    
    gyro->x = (buffer[8] << 8) | buffer[9];
    gyro->y = (buffer[10] << 8) | buffer[11];
    gyro->z = (buffer[12] << 8) | buffer[13];
    
    return ESP_OK;
}