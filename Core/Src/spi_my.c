#include "spi_my.h"
#include "bmp388.h"
#include <string.h>
#include <math.h>

/* External functions */
extern void UART_Print(const char* str);

extern SPI_HandleTypeDef hspi2;




void SPI2_CS_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // Enable GPIO clock for CS pin (GPIOE)
    __HAL_RCC_GPIOE_CLK_ENABLE();
    
    // Configure CS pin as output
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    
    // Initialize CS pin to high (inactive) state
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);
}

/* SPI2 Read/Write Byte */
uint8_t SPI2_ReadWriteByte(uint8_t TxData) {
    uint8_t RxData = 0;
    
    HAL_SPI_TransmitReceive(&hspi2, &TxData, &RxData, 1, HAL_MAX_DELAY);
    
    return RxData;
}

/* SPI2 Receive Data */
void Drv_SPI2_Receive(uint8_t *pData, uint16_t Size) {
    HAL_SPI_Receive(&hspi2, pData, Size, HAL_MAX_DELAY);
}

/* SPI2 Transmit Data */
void Drv_SPI2_Transmit(uint8_t *pData, uint16_t Size) {
    HAL_SPI_Transmit(&hspi2, pData, Size, HAL_MAX_DELAY);
}

/* Configure SPI2 for DWM1000 */
void SPI_ConfigureForDWM1000(void) {
    UART_Print("[DEBUG] SPI_ConfigureForDWM1000: Starting configuration\r\n");
    HAL_Delay(10);
    
    // 首先保存当前配置
    uint32_t currentPrescaler = hspi2.Init.BaudRatePrescaler;
    uint32_t currentCPOL = hspi2.Init.CLKPolarity;
    uint32_t currentCPHA = hspi2.Init.CLKPhase;
    
    char buf[64];
    sprintf(buf, "[DEBUG] Current SPI2 config: CPOL=%d, CPHA=%d, BaudRate=%d\r\n",
            currentCPOL == SPI_POLARITY_HIGH ? 1 : 0,
            currentCPHA == SPI_PHASE_2EDGE ? 1 : 0,
            currentPrescaler);
    UART_Print(buf);
    HAL_Delay(10);
    
    // 检查SPI2时钟
    if (__HAL_RCC_SPI2_IS_CLK_ENABLED()) {
        UART_Print("[DEBUG] SPI2 clock is enabled\r\n");
    } else {
        UART_Print("[DEBUG] SPI2 clock is NOT enabled, enabling now\r\n");
        __HAL_RCC_SPI2_CLK_ENABLE();
    }
    HAL_Delay(10);
    
    // 设置SPI2参数为DWM1000推荐值
    UART_Print("[DEBUG] Setting SPI parameters for DWM1000\r\n");
    HAL_Delay(10);
    
    // 先尝试反初始化SPI2
    UART_Print("[DEBUG] De-initializing SPI2\r\n");
    HAL_SPI_DeInit(&hspi2);
    HAL_Delay(20);
    
    // DWM1000 uses SPI mode 0 (CPOL=0, CPHA=0)
    hspi2.Instance = SPI2;
    hspi2.Init.Mode = SPI_MODE_MASTER;
    hspi2.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;    // CPOL=0
    hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;        // CPHA=0
    hspi2.Init.NSS = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256; // 非常低的速度以确保稳定性
    hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial = 10;
    
    UART_Print("[DEBUG] Calling HAL_SPI_Init\r\n");
    HAL_Delay(10);
    
    // 初始化SPI并检查结果
    HAL_StatusTypeDef status = HAL_SPI_Init(&hspi2);
    if (status != HAL_OK) {
        sprintf(buf, "[ERROR] SPI2 initialization failed with status %d\r\n", status);
        UART_Print(buf);
        HAL_Delay(10);
        
        // 尝试恢复到原始配置
        UART_Print("[DEBUG] Trying to restore original SPI configuration\r\n");
        HAL_Delay(10);
        
        hspi2.Init.CLKPolarity = currentCPOL;
        hspi2.Init.CLKPhase = currentCPHA;
        hspi2.Init.BaudRatePrescaler = currentPrescaler;
        
        if (HAL_SPI_Init(&hspi2) != HAL_OK) {
            UART_Print("[ERROR] Failed to restore original SPI configuration\r\n");
        } else {
            UART_Print("[DEBUG] Original SPI configuration restored\r\n");
        }
    } else {
        UART_Print("[DEBUG] SPI2 configured for DWM1000 (Mode 0, low speed)\r\n");
    }
    
    HAL_Delay(20);
    UART_Print("[DEBUG] SPI_ConfigureForDWM1000: Configuration completed\r\n");
    HAL_Delay(10);
} 


