#ifndef __SENSOR_H
#define __SENSOR_H

#include "stm32f4xx_hal.h"
#include "spi.h"

// LSM9DS1 ?????
#define LSM9DS1_ACC_GYRO_ADDR  0x6B
#define LSM9DS1_MAG_ADDR       0x1E
#define LSM9DS1_CTRL_REG1_G    0x10
#define LSM9DS1_CTRL_REG4      0x1E
#define LSM9DS1_CTRL_REG1_M    0x20
#define LSM9DS1_CTRL_REG2_M    0x21
#define LSM9DS1_OUT_X_L_G      0x18
#define LSM9DS1_OUT_X_L_XL     0x28
#define LSM9DS1_OUT_X_L_M      0x28

// BMP388 ?????
#define BMP388_ADDR            0x77
#define BMP388_OSR             0x1C
#define BMP388_PWR_CTRL        0x1B
#define BMP388_DATA_0          0x04

void LSM9DS1_Init(void);
void BMP388_Init(void);
void LSM9DS1_ReadData(float *accel, float *gyro, float *mag);
void BMP388_ReadData(float *pressure, float *temp);

#endif /* __SENSOR_H */








