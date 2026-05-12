/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi.c
  * @brief   This file provides code for the configuration
  *          of the SPI instances.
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
/* Includes ------------------------------------------------------------------*/
#include "spi.h"
#include "main.h"

/* USER CODE BEGIN 0 */
//static SPIMode_t currentSpiMode = SPI_MODE_LSM9DS1;
/* USER CODE END 0 */

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
//static SPIMode_t currentSpiMode =SPI_MODE_LSM9DS1 ;



/**void MX_SPI1_Configure(SPIMode_t mode) {
    if (currentSpiMode == mode) {
        return;
    }


    __HAL_SPI_DISABLE(&hspi1);
    HAL_SPI_DeInit(&hspi1);


    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; 
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 10;


    if (mode == SPI_MODE_LSM9DS1) {
        hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH; 
        hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;      
    } else if (mode == SPI_MODE_BMP388) {
        hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;  
        hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;      
    }

    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        UART_Transmit("SPI Config Failed\r\n");
        Error_Handler();
    }

    __HAL_SPI_ENABLE(&hspi1);
    currentSpiMode = mode;
}***/


/**void MX_SPI1_Init(void) {
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
	
	hspi1.Init.CRCPolynomial = 10;
	hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
	
	
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        UART_Transmit("SPI1 Init failed\r\n");
        Error_Handler();
    }
	
	currentSpiMode = SPI_MODE_LSM9DS1;     //
	
}**/



/**void MX_SPI1_Configure(SPIMode_t mode) {
    switch(mode) {
        case SPI_MODE_LSM9DS1:
            hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
            hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
            break;
        case SPI_MODE_LSM9DS1_MAG:
            hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
            hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
            break;
        case SPI_MODE_BMP388:
            hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
            hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
            break;
    }
    HAL_SPI_Init(&hspi1);
}***/

void MX_SPI1_Init(void) {
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;  // LSM9DS1 XG用LOW，M用HIGH
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;      // LSM9DS1 XG用1EDGE，M用2EDGE
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256; // 使用最低速率
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }
}


/**void MX_SPI1_Configure(SPIMode_t mode) {
    if (mode == SPI_MODE_LSM9DS1) {
        hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
        hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    } else if (mode == SPI_MODE_LSM9DS1_MAG) { 
        hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
        hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    } else if (mode == SPI_MODE_BMP388) {
        hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
        hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    }
    HAL_SPI_Init(&hspi1);
}***/






void HAL_SPI_MspInit(SPI_HandleTypeDef* spiHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(spiHandle->Instance==SPI1)
  {
  /* USER CODE BEGIN SPI1_MspInit 0 */

  /* USER CODE END SPI1_MspInit 0 */
    /* SPI1 clock enable */
    __HAL_RCC_SPI1_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**SPI1 GPIO Configuration
    PB3     ------> SPI1_SCK
    PB4     ------> SPI1_MISO
    PB5     ------> SPI1_MOSI
    */
    GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN SPI1_MspInit 1 */

  /* USER CODE END SPI1_MspInit 1 */
  }
  else if(spiHandle->Instance==SPI2)
  {
  /* USER CODE BEGIN SPI2_MspInit 0 */

  /* USER CODE END SPI2_MspInit 0 */
    /* SPI2 clock enable */
    __HAL_RCC_SPI2_CLK_ENABLE();
  
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**SPI2 GPIO Configuration    
    PB13     ------> SPI2_SCK
    PB15     ------> SPI2_MOSI
    PC2      ------> SPI2_MISO
    */
    GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN SPI2_MspInit 1 */

  /* USER CODE END SPI2_MspInit 1 */
  }
}

void HAL_SPI_MspDeInit(SPI_HandleTypeDef* spiHandle)
{

  if(spiHandle->Instance==SPI1)
  {
  /* USER CODE BEGIN SPI1_MspDeInit 0 */

  /* USER CODE END SPI1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_SPI1_CLK_DISABLE();

    /**SPI1 GPIO Configuration
    PB3     ------> SPI1_SCK
    PB4     ------> SPI1_MISO
    PB5     ------> SPI1_MOSI
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5);

  /* USER CODE BEGIN SPI1_MspDeInit 1 */

  /* USER CODE END SPI1_MspDeInit 1 */
  }
  else if(spiHandle->Instance==SPI2)
  {
  /* USER CODE BEGIN SPI2_MspDeInit 0 */

  /* USER CODE END SPI2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_SPI2_CLK_DISABLE();
  
    /**SPI2 GPIO Configuration    
    PB13     ------> SPI2_SCK
    PB15     ------> SPI2_MOSI
    PC2      ------> SPI2_MISO
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_13|GPIO_PIN_15);
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_2);

  /* USER CODE BEGIN SPI2_MspDeInit 1 */

  /* USER CODE END SPI2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

// 针对LSM9DS1_XG配置SPI
void SPI_ConfigureForLSM9DS1_XG(void) {
    /* 仅当当前配置不是LSM9DS1_XG模式时才更新 */
    static uint8_t currentPol = 0xFF;
    static uint8_t currentPha = 0xFF;
    static uint8_t currentBaud = 0xFF;
    
    uint8_t newPol = SPI_POLARITY_LOW;
    uint8_t newPha = SPI_PHASE_1EDGE;
    uint8_t newBaud = SPI_BAUDRATEPRESCALER_64;
    
    if (currentPol != newPol || currentPha != newPha || currentBaud != newBaud) {
        hspi1.Init.CLKPolarity = newPol;
        hspi1.Init.CLKPhase = newPha;
        hspi1.Init.BaudRatePrescaler = newBaud;
        
        /* 只有在配置改变时才重新初始化 */
        if (HAL_SPI_Init(&hspi1) != HAL_OK) {
            /* 处理错误 */
            Error_Handler();
        }
        
        /* 更新当前配置状态 */
        currentPol = newPol;
        currentPha = newPha;
        currentBaud = newBaud;
    }
}

// 针对LSM9DS1_M配置SPI
void SPI_ConfigureForLSM9DS1_M(void) {
    /* 仅当当前配置不是LSM9DS1_M模式时才更新 */
    static uint8_t currentPol = 0xFF;
    static uint8_t currentPha = 0xFF;
    static uint8_t currentBaud = 0xFF;
    
    uint8_t newPol = SPI_POLARITY_HIGH;
    uint8_t newPha = SPI_PHASE_2EDGE;
    uint8_t newBaud = SPI_BAUDRATEPRESCALER_64;
    
    if (currentPol != newPol || currentPha != newPha || currentBaud != newBaud) {
        hspi1.Init.CLKPolarity = newPol;
        hspi1.Init.CLKPhase = newPha;
        hspi1.Init.BaudRatePrescaler = newBaud;
        
        /* 只有在配置改变时才重新初始化 */
        if (HAL_SPI_Init(&hspi1) != HAL_OK) {
            /* 处理错误 */
            Error_Handler();
        }
        
        /* 更新当前配置状态 */
        currentPol = newPol;
        currentPha = newPha;
        currentBaud = newBaud;
    }
}

/* SPI2 init function */
void MX_SPI2_Init(void)
{
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
}


