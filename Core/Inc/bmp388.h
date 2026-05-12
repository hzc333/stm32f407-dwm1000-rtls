#ifndef __BMP388_H
#define __BMP388_H

#include "main.h"
#include "spi_my.h"
#include "sensor_config.h"

// BMP388 Calibration Data Structure
typedef struct {
    double par_t1;
    double par_t2;
    double par_t3;
    double par_p1;
    double par_p2;
    double par_p3;
    double par_p4;
    double par_p5;
    double par_p6;
    double par_p7;
    double par_p8;
    double par_p9;
    double par_p10;
    double par_p11;
    double t_lin;
} bmp388_calib_data;

// BMP388 Data Structure
typedef struct {
    uint8_t bmp388_id;
    uint8_t data_buf[20];
    uint16_t par_t1;
    uint16_t par_t2;
    int8_t par_t3;
    int16_t par_p1;
    int16_t par_p2;
    int8_t par_p3;
    int8_t par_p4;
    uint16_t par_p5;
    uint16_t par_p6;
    int8_t par_p7;
    int8_t par_p8;
    int16_t par_p9;
    int8_t par_p10;
    int8_t par_p11;
    uint32_t Pressure_raw;
    uint32_t Temperature_raw;
    double Pre_calib;
    float baro_Height;
} BMP388_Structure;

// BMP388 NVM calibration parameter addresses
#define NVM_PAR_T1             0x31
#define NVM_PAR_P1             0x8E
#define NVM_PAR_P5             0x95

// Function Prototypes
uint8_t BMP388_Init(void);
uint8_t BMP388_TryAllSPIModes(void);
uint8_t BMP388_ReadReg(uint8_t reg);
void BMP388_WriteReg(uint8_t reg, uint8_t value);
void BMP388_ReadRegs(uint8_t reg, uint8_t *data, uint8_t len);
float BMP388_SimpleTemperature(uint32_t raw_temp);
float BMP388_SimplePressure(uint32_t raw_press);
void BMP388_Task(void* argument);

#endif /* __BMP388_H */ 


