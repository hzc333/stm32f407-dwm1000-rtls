#include "sensor.h"
#include "spi.h"

extern SPI_HandleTypeDef hspi1;

void LSM9DS1_AccGyro_CS_Low(void) { LSM9DS1_ACC_GYRO_CS_LOW(); }
void LSM9DS1_AccGyro_CS_High(void) { LSM9DS1_ACC_GYRO_CS_HIGH(); }
void LSM9DS1_Mag_CS_Low(void) { LSM9DS1_MAG_CS_LOW(); }
void LSM9DS1_Mag_CS_High(void) { LSM9DS1_MAG_CS_HIGH(); }
void BMP388_CS_Low(void) { BMP388_CS_LOW(); }
void BMP388_CS_High(void) { BMP388_CS_HIGH(); }


static void SPI_WriteRegister(void (*cs_low)(void), void (*cs_high)(void), uint8_t reg, uint8_t value) {
    reg &= 0x7F; 
    cs_low();    
    HAL_SPI_Transmit(&hspi1, &reg, 1, 1000);
    HAL_SPI_Transmit(&hspi1, &value, 1, 1000); 
    cs_high();   // ????
}

static void SPI_ReadRegisters(void (*cs_low)(void), void (*cs_high)(void), uint8_t reg, uint8_t *buffer, uint16_t len) {
    reg |= 0x80; 
    cs_low();   
    HAL_SPI_Transmit(&hspi1, &reg, 1, 1000); 
    HAL_SPI_Receive(&hspi1, buffer, len, 1000);
    cs_high();   
}

void LSM9DS1_Init(void) {
   
    SPI_WriteRegister(LSM9DS1_AccGyro_CS_Low, LSM9DS1_AccGyro_CS_High, LSM9DS1_CTRL_REG1_G, 0xC0); 
    SPI_WriteRegister(LSM9DS1_AccGyro_CS_Low, LSM9DS1_AccGyro_CS_High, 0x20, 0x70); 

   
    SPI_WriteRegister(LSM9DS1_Mag_CS_Low, LSM9DS1_Mag_CS_High, LSM9DS1_CTRL_REG1_M, 0x1C);
    SPI_WriteRegister(LSM9DS1_Mag_CS_Low, LSM9DS1_Mag_CS_High, LSM9DS1_CTRL_REG2_M, 0x00); 
}

void BMP388_Init(void) {
  
    SPI_WriteRegister(BMP388_CS_Low, BMP388_CS_High, BMP388_OSR, 0x03);
    SPI_WriteRegister(BMP388_CS_Low, BMP388_CS_High, BMP388_PWR_CTRL, 0x33); 
}

void LSM9DS1_ReadData(float *accel, float *gyro, float *mag) {
    uint8_t buffer[6];
    int16_t raw_data;

    // ?????
    SPI_ReadRegisters(LSM9DS1_AccGyro_CS_Low, LSM9DS1_AccGyro_CS_High, LSM9DS1_OUT_X_L_XL, buffer, 6);
    raw_data = (int16_t)(buffer[0] | (buffer[1] << 8));
    accel[0] = raw_data * 0.000061f; // ±2g, 0.061mg/LSB
    raw_data = (int16_t)(buffer[2] | (buffer[3] << 8));
    accel[1] = raw_data * 0.000061f;
    raw_data = (int16_t)(buffer[4] | (buffer[5] << 8));
    accel[2] = raw_data * 0.000061f;

    // ?????
    SPI_ReadRegisters(LSM9DS1_AccGyro_CS_Low, LSM9DS1_AccGyro_CS_High, LSM9DS1_OUT_X_L_G, buffer, 6);
    raw_data = (int16_t)(buffer[0] | (buffer[1] << 8));
    gyro[0] = raw_data * 0.00875f; // 245dps, 8.75mdps/LSB
    raw_data = (int16_t)(buffer[2] | (buffer[3] << 8));
    gyro[1] = raw_data * 0.00875f;
    raw_data = (int16_t)(buffer[4] | (buffer[5] << 8));
    gyro[2] = raw_data * 0.00875f;

    // ?????
    SPI_ReadRegisters(LSM9DS1_Mag_CS_Low, LSM9DS1_Mag_CS_High, LSM9DS1_OUT_X_L_M, buffer, 6);
    raw_data = (int16_t)(buffer[0] | (buffer[1] << 8));
    mag[0] = raw_data * 0.00014f; // ±4 gauss, 0.14mG/LSB
    raw_data = (int16_t)(buffer[2] | (buffer[3] << 8));
    mag[1] = raw_data * 0.00014f;
    raw_data = (int16_t)(buffer[4] | (buffer[5] << 8));
    mag[2] = raw_data * 0.00014f;
}

void BMP388_ReadData(float *pressure, float *temp) {
    uint8_t buffer[6];
    SPI_ReadRegisters(BMP388_CS_Low, BMP388_CS_High, BMP388_DATA_0, buffer, 6);

    uint32_t raw_press = (buffer[2] << 16) | (buffer[1] << 8) | buffer[0];
    uint32_t raw_temp = (buffer[5] << 16) | (buffer[4] << 8) | buffer[3];

    *pressure = raw_press / 1600.0f; // ???????,?????
    *temp = raw_temp / 5120.0f;      // ???????,?????
} 


