#include "spi_my.h"
#include "main.h"
#include <string.h>
#include <stdio.h>

/* 外部变量 */
extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;
extern void UART_Print(const char* str);

/* SPI1 基本函数已存在于项目中，以下实现主要集中在SPI2上 */

/* SPI2 初始化 */
void SPI2_Init(void) {
    /* 注意：MX_SPI2_Init 函数已在 spi.c 中实现，只需在主函数中调用 */
    
    /* 输出调试信息 */
    UART_Print("SPI2 initialized for DWM1000\r\n");
}

/* SPI2 CS引脚初始化 - 已在 DWM1000_CS_Init 中实现 */
void SPI2_CS_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    /* 使能GPIOE时钟 */
    __HAL_RCC_GPIOE_CLK_ENABLE();
    
    /* 配置CS引脚为输出 */
    GPIO_InitStruct.Pin = GPIO_PIN_8;  /* DWM1000_CS_PIN */
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);  /* DWM1000_CS_PORT */
    
    /* 初始状态为高电平（非选中） */
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);
    
    UART_Print("SPI2 CS pin initialized for DWM1000\r\n");
}

/* SPI2 读写一个字节 */
uint8_t SPI2_ReadWriteByte(uint8_t TxData) {
    uint8_t RxData = 0;
    
    if (HAL_SPI_TransmitReceive(&hspi2, &TxData, &RxData, 1, 100) != HAL_OK) {
        /* 如果SPI传输失败 */
        UART_Print("SPI2 transfer error\r\n");
    }
    
    return RxData;
}

/* SPI2 接收多个字节 */
void Drv_SPI2_Receive(uint8_t *pData, uint16_t Size) {
    if (HAL_SPI_Receive(&hspi2, pData, Size, 500) != HAL_OK) {
        /* 如果SPI接收失败 */
        UART_Print("SPI2 receive error\r\n");
    }
}

/* SPI2 发送多个字节 */
void Drv_SPI2_Transmit(uint8_t *pData, uint16_t Size) {
    if (HAL_SPI_Transmit(&hspi2, pData, Size, 500) != HAL_OK) {
        /* 如果SPI发送失败 */
        UART_Print("SPI2 transmit error\r\n");
    }
}

/* 配置SPI2为DWM1000工作模式 */
void SPI_ConfigureForDWM1000(void) {
    /* DWM1000通常使用SPI模式0 (CPOL=0, CPHA=0) */
    hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
    /* 初期使用较低频率，稳定后可提高 */
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
    
    if (HAL_SPI_Init(&hspi2) != HAL_OK) {
        UART_Print("SPI2 configuration for DWM1000 failed\r\n");
    } else {
        UART_Print("SPI2 configured for DWM1000\r\n");
    }
} 