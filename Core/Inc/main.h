/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <stdio.h>
#include <string.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sensor_config.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
// LSM9DS1 数据结构
typedef struct {
    float accel_x;
    float accel_y;
    float accel_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float mag_x;
    float mag_y;
    float mag_z;
} LSM9DS1_Data_t;

// BMP388 数据结构
typedef struct {
    float temperature;
    float pressure;
} BMP388_Data_t;
/* USER CODE END ET */




#define ACCEL_SENSITIVITY 0.061f  
#define GYRO_SENSITIVITY 0.007476f  
#define MAG_SENSITIVITY 0.14f   
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);
void SystemClock_Config(void);
void UART_Transmit(const char *str);
void LSM9DS1_Task(void* argument);
void BMP388_Task(void* argument);
uint8_t BMP388_Init(void);
void BMP388_InitSPI(void);
uint8_t BMP388_ReadReg(uint8_t reg);
void BMP388_WriteReg(uint8_t reg, uint8_t value);
uint8_t BMP388_TryAllSPIModes(void);
void UART_Print(const char* str);
float BMP388_SimplePressure(uint32_t raw_press);
uint8_t BMP388_ReadID_Method2(void);
uint8_t DWM1000_TryAllSPIModes(void);
uint8_t AnalyzeDeviceID(uint8_t* data, uint8_t mode, uint8_t method) ;
float BMP388_SimpleTemperature(uint32_t raw_temp);
void BMP388_CheckHardware(void);
#define SPI0_CS0_Pin GPIO_PIN_6
#define SPI0_CS0_GPIO_Port GPIOA
#define SPI0_CS2_Pin GPIO_PIN_7
#define SPI0_CS2_GPIO_Port GPIOC
#define SPI0_CS1_Pin GPIO_PIN_9
#define SPI0_CS1_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
