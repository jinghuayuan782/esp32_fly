#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c.h"

#define MPU6050_ADDR 0x68
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_GYRO_XOUT_H 0x43

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} mpu6050_raw_data_t;

esp_err_t mpu6050_init(i2c_port_t i2c_num);
esp_err_t mpu6050_read_accel(i2c_port_t i2c_num, mpu6050_raw_data_t *data);
esp_err_t mpu6050_read_gyro(i2c_port_t i2c_num, mpu6050_raw_data_t *data);
esp_err_t mpu6050_read_all(i2c_port_t i2c_num, mpu6050_raw_data_t *accel, mpu6050_raw_data_t *gyro, int16_t *temp);

#endif