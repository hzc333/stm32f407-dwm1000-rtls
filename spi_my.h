#ifndef __SPI_MY_H
#define __SPI_MY_H

#include "main.h"

// SPI read bit mask
#define SPI_RD_MASK 0x80

// Function prototypes
void SPI1_Init(void);
void SPI1_GPIO_Init(void);
void SPI1_SetSpeed(uint8_t SPI_BaudRatePrescaler);
uint8_t SPI1_ReadWriteByte(uint8_t TxData);

// SPI2 functions for DWM1000
void SPI2_Init(void);
void SPI2_CS_Init(void);
uint8_t SPI2_ReadWriteByte(uint8_t TxData);
void Drv_SPI2_Receive(uint8_t *pData, uint16_t Size);
void Drv_SPI2_Transmit(uint8_t *pData, uint16_t Size);
void SPI_ConfigureForDWM1000(void);

// SPI 配置函数
void SPI_ConfigureForLSM9DS1_XG(void);
void SPI_ConfigureForLSM9DS1_M(void);
void SPI_ConfigureForBMP388(void);

// BMP388 SPI functions
uint8_t BMP388_ReadReg(uint8_t reg);
void BMP388_WriteReg(uint8_t reg, uint8_t value);
void BMP388_ReadRegs(uint8_t reg, uint8_t *data, uint8_t len);
uint8_t BMP388_Init(void);
uint8_t BMP388_TryAllSPIModes(void);
float BMP388_SimpleTemperature(uint32_t raw_temp);
float BMP388_SimplePressure(uint32_t raw_press);

// BMP388 Calibration functions
void BMP388_GetCalib_data(void);
void BMP388_CompensateTemperature(uint32_t uncomp_temp);
double BMP388_CompensatePressure(uint32_t uncomp_press);

// BMP388 register definitions
#define BMP3_REG_CHIP_ID      0x00
#define BMP3_REG_STATUS       0x03
#define BMP3_REG_DATA         0x04
#define BMP3_REG_PWR_CTRL     0x1B
#define BMP3_REG_OSR          0x1C
#define BMP3_REG_ODR          0x1D
#define BMP3_REG_CONFIG       0x1F
#define BMP3_REG_CMD          0x7E
#define BMP388_IF_CONF        0x1A

#endif /* __SPI_MY_H */ 