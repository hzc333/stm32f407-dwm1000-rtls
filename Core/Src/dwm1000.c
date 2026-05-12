#include "dwm1000.h"
#include "spi_my.h"
#include <string.h>
#include <stdio.h>
#include "deca_device_api.h"
#include "deca_regs.h"
/* External variables */
extern SPI_HandleTypeDef hspi2;
extern SemaphoreHandle_t spiMutex;
extern SemaphoreHandle_t uartMutex;

/* Private variables */
char uart_buffer[128];

/* External functions */
extern void UART_Print(const char* str);

/* Private function prototypes */
static void SPI2_Config(void);

/* SPI2 Configuration */
static void SPI2_Config(void) {
    hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
    HAL_SPI_Init(&hspi2);
}

/* Chip Select control functions */
void DWM1000_CS_Low(void) {
    HAL_GPIO_WritePin(DWM1000_CS_PORT, DWM1000_CS_PIN, GPIO_PIN_RESET);
}

void DWM1000_CS_High(void) {
    HAL_GPIO_WritePin(DWM1000_CS_PORT, DWM1000_CS_PIN, GPIO_PIN_SET);
}

void reset_DW1000(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	// Enable GPIO used for DW1000 reset
	// done by main.c(MX_GPIO_Init) 

	//drive the RSTn pin low
	HAL_GPIO_WritePin(DWM1000_RST_PORT, DWM1000_RST_PIN, GPIO_PIN_RESET);
	
	//put the pin back to tri-state ... as input
	GPIO_InitStruct.Pin = DWM1000_RST_PIN;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(DWM1000_RST_PORT, &GPIO_InitStruct);

  	HAL_Delay(2);
}

static void SPI_ChangeRate(SPI_TypeDef *SPIx, uint16_t scalingfactor)
{
	uint16_t tmpreg = 0;

	/* Get the SPIx CR1 value */
	tmpreg = SPIx->CR1;

	/*clear the scaling bits*/
	tmpreg &= 0xFFC7;

	/*set the scaling bits*/
	tmpreg |= scalingfactor;

	/* Write to SPIx CR1 */
	SPIx->CR1 = tmpreg;
}

void spi_set_rate_low(void)
{
    SPI_ChangeRate(DWM1000_SPI_Handle.Instance, SPI_BAUDRATEPRESCALER_32);
}

void spi_set_rate_high(void)
{
    SPI_ChangeRate(DWM1000_SPI_Handle.Instance, SPI_BAUDRATEPRESCALER_4);
}

/* Read DWM1000 device ID */
uint32_t DWM1000_ReadDeviceID(void) {
    uint8_t header = DWM1000_DEV_ID | DWM1000_READ;
    uint8_t data[4] = {0};
    uint32_t deviceId = 0;
    HAL_StatusTypeDef status;
    
    // Debug output
    UART_Print("[UWB] Attempting to read DWM1000 Device ID...\r\n");
    
    // Take SPI mutex with timeout
    if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        UART_Print("[UWB] Failed to take SPI mutex!\r\n");
        return 0;
    }
    
    // Configure SPI for DWM1000 (Mode 0, low speed)
    hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256; // 降低速度以确保稳定性
    HAL_SPI_Init(&hspi2);
    
    // Ensure CS pin is high initially (inactive)
    DWM1000_CS_High();
    HAL_Delay(2);
    
    // 开始字节到字节的读取过程
    // 步骤1: CS拉低开始传输
    DWM1000_CS_Low();
    HAL_Delay(1);
    
    // 步骤2: 发送读取命令 (DEV_ID register | READ bit)
    status = HAL_SPI_Transmit(&hspi2, &header, 1, 100);
    if (status != HAL_OK) {
        sprintf(uart_buffer, "[UWB] Command TX failed: %d\r\n", status);
        UART_Print(uart_buffer);
        DWM1000_CS_High();
        xSemaphoreGive(spiMutex);
        return 0;
    }
    
    // 步骤3: 字节到字节的接收4字节设备ID
    for (int i = 0; i < 4; i++) {
        uint8_t dummy = 0x00;
        uint8_t rx_byte = 0;
        
        // 发送一个空字节并接收一个数据字节
        status = HAL_SPI_TransmitReceive(&hspi2, &dummy, &rx_byte, 1, 50);
        if (status != HAL_OK) {
            sprintf(uart_buffer, "[UWB] Byte %d RX failed: %d\r\n", i, status);
            UART_Print(uart_buffer);
            // 继续尝试，不立即退出
        }
        
        data[i] = rx_byte;
        
        // 输出每个字节的接收结果以便调试
        sprintf(uart_buffer, "[UWB] Received byte %d: 0x%02X\r\n", i, data[i]);
        UART_Print(uart_buffer);
    }
    
    // 步骤4: CS拉高结束传输
    DWM1000_CS_High();
    
    // 步骤5: 释放SPI互斥锁
    xSemaphoreGive(spiMutex);
    
    // 打印收到的4个字节以便调试
    sprintf(uart_buffer, "[UWB] Raw bytes: 0x%02X 0x%02X 0x%02X 0x%02X\r\n", 
            data[0], data[1], data[2], data[3]);
    UART_Print(uart_buffer);
    
    // 尝试不同字节顺序组合，查找有效的设备ID
    // 尝试1: 标准字节顺序 (Little Endian)
    deviceId = ((uint32_t)data[3] << 24) | 
               ((uint32_t)data[2] << 16) | 
               ((uint32_t)data[1] << 8) | 
               (uint32_t)data[0];
               
    if (deviceId == DWM1000_DEVICE_ID) {
        sprintf(uart_buffer, "[UWB] Found valid device ID (LE): 0x%08lX\r\n", deviceId);
        UART_Print(uart_buffer);
        return deviceId;
    }
    
    // 尝试2: 大端字节顺序 (Big Endian)
    uint32_t altId = ((uint32_t)data[0] << 24) | 
                      ((uint32_t)data[1] << 16) | 
                      ((uint32_t)data[2] << 8) | 
                      (uint32_t)data[3];
                      
    if (altId == DWM1000_DEVICE_ID) {
        sprintf(uart_buffer, "[UWB] Found valid device ID (BE): 0x%08lX\r\n", altId);
        UART_Print(uart_buffer);
        return altId;
    }
    
    // 尝试3: 混合字节顺序1 (很多DWM1000会返回这样的顺序)
    uint32_t altId2 = ((uint32_t)data[1] << 24) | 
                       ((uint32_t)data[0] << 16) | 
                       ((uint32_t)data[3] << 8) | 
                       (uint32_t)data[2];
                       
    if (altId2 == DWM1000_DEVICE_ID) {
        sprintf(uart_buffer, "[UWB] Found valid device ID (Mixed1): 0x%08lX\r\n", altId2);
        UART_Print(uart_buffer);
        return altId2;
    }
    
    // 尝试4: 混合字节顺序2
    uint32_t altId3 = ((uint32_t)data[2] << 24) | 
                       ((uint32_t)data[3] << 16) | 
                       ((uint32_t)data[0] << 8) | 
                       (uint32_t)data[1];
                       
    if (altId3 == DWM1000_DEVICE_ID) {
        sprintf(uart_buffer, "[UWB] Found valid device ID (Mixed2): 0x%08lX\r\n", altId3);
        UART_Print(uart_buffer);
        return altId3;
    }
    
    // 如果没找到匹配，返回原始值并报告
    sprintf(uart_buffer, "[UWB] No valid ID match. Using: 0x%08lX\r\n", deviceId);
    UART_Print(uart_buffer);
    return deviceId;
}

/* Write data to DWM1000 register */
void DWM1000_WriteReg(uint8_t reg, uint16_t offset, uint8_t *data, uint16_t len) {
    uint8_t header[3];
    uint8_t headerLen = 1;
    
    xSemaphoreTake(spiMutex, portMAX_DELAY);
    
    SPI2_Config();
    
    // Prepare header
    header[0] = reg | DWM1000_WRITE;
    
    // If offset provided, include in header
    if (offset > 0) {
        header[0] |= DWM1000_SUB_INDEX;
        header[1] = (uint8_t)offset;
        headerLen++;
        
        // Check for extended sub-index
        if (offset > 127) {
            header[0] |= DWM1000_SUB_EXT;
            header[1] = (uint8_t)(offset & 0x7F) | 0x80;
            header[2] = (uint8_t)(offset >> 7);
            headerLen++;
        }
    }
    
    DWM1000_CS_Low();
    HAL_SPI_Transmit(&hspi2, header, headerLen, HAL_MAX_DELAY);
    HAL_SPI_Transmit(&hspi2, data, len, HAL_MAX_DELAY);
    DWM1000_CS_High();
    
    xSemaphoreGive(spiMutex);
}

/* Read data from DWM1000 register */
void DWM1000_ReadReg(uint8_t reg, uint16_t offset, uint8_t *data, uint16_t len) {
    uint8_t header[3];
    uint8_t headerLen = 1;
    
    xSemaphoreTake(spiMutex, portMAX_DELAY);
    
    SPI2_Config();
    
    // Prepare header
    header[0] = reg | DWM1000_READ;
    
    // If offset provided, include in header
    if (offset > 0) {
        header[0] |= DWM1000_SUB_INDEX;
        header[1] = (uint8_t)offset;
        headerLen++;
        
        // Check for extended sub-index
        if (offset > 127) {
            header[0] |= DWM1000_SUB_EXT;
            header[1] = (uint8_t)(offset & 0x7F) | 0x80;
            header[2] = (uint8_t)(offset >> 7);
            headerLen++;
        }
    }
    
    DWM1000_CS_Low();
    HAL_SPI_Transmit(&hspi2, header, headerLen, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi2, data, len, HAL_MAX_DELAY);
    DWM1000_CS_High();
    
    xSemaphoreGive(spiMutex);
}

/* Initialize DWM1000 */
uint8_t DWM1000_Init(void) {
    uint32_t deviceId;
    uint8_t retry_count = 0;
    uint8_t config_retry = 0;
    uint8_t spi_mode = 0;
    uint8_t success = 0;
    
    UART_Print("\r\n[UWB] Starting DWM1000 Initialization...\r\n");
    
    // 确保CS引脚为高电平（非活动）初始状态
    DWM1000_CS_High();
    HAL_Delay(10);
    
    // 测试不同的SPI模式读取设备ID
    while (retry_count < 5 && !success) {
        // 配置SPI模式
        switch (spi_mode) {
            case 0: // 模式0 (CPOL=0, CPHA=0) - 推荐DWM1000模式
                hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
                hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
                break;
            case 1: // 模式1 (CPOL=0, CPHA=1)
                hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
                hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
                break;
            case 2: // 模式2 (CPOL=1, CPHA=0)
                hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
                hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
                break;
            case 3: // 模式3 (CPOL=1, CPHA=1)
                hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
                hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
                break;
            default:
                // 回到推荐模式
                spi_mode = 0;
                hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
                hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
                break;
        }
        
        // 更新波特率 - 每次重试减半速度
        uint32_t baudrate_values[] = {
            SPI_BAUDRATEPRESCALER_64,
            SPI_BAUDRATEPRESCALER_128,
            SPI_BAUDRATEPRESCALER_256,
            SPI_BAUDRATEPRESCALER_256,
            SPI_BAUDRATEPRESCALER_256
        };
        hspi2.Init.BaudRatePrescaler = baudrate_values[retry_count];
        
        // 重新初始化SPI
        HAL_SPI_Init(&hspi2);
        
        sprintf(uart_buffer, "[UWB] Try %d: Using SPI Mode %d (CPOL=%d, CPHA=%d), BaudRate=%d\r\n", 
                retry_count + 1, 
                spi_mode,
                (hspi2.Init.CLKPolarity == SPI_POLARITY_HIGH) ? 1 : 0,
                (hspi2.Init.CLKPhase == SPI_PHASE_2EDGE) ? 1 : 0,
                hspi2.Init.BaudRatePrescaler);
        UART_Print(uart_buffer);
        
        // 读取设备ID
        deviceId = DWM1000_ReadDeviceID();
        HAL_Delay(5);
        
        // 验证设备ID - 接受多种可能的字节序排列
        if (deviceId == DWM1000_DEVICE_ID || 
            deviceId == 0x30010ADE ||   // 字节序颠倒的DECA
            deviceId == 0xDECA0130 ||   // 另一种常见字节序
            deviceId == 0x01CA3000) {   // 另一种已观察到的字节序
            
            sprintf(uart_buffer, "[UWB] Device ID Valid: 0x%08lX - SPI Mode %d working!\r\n", 
                    deviceId, spi_mode);
            UART_Print(uart_buffer);
            success = 1;
            break;
        }
        
        // 准备下一次尝试
        retry_count++;
        spi_mode = (spi_mode + 1) % 4;  // 尝试下一个SPI模式
        HAL_Delay(100);  // 等待系统稳定
    }
    
    // 如果找不到有效的SPI模式，返回失败
    if (!success) {
        UART_Print("[UWB] Failed to get valid device ID after all attempts\r\n");
        return 0;
    }
    
    // 复位设备准备配置
    UART_Print("[UWB] Resetting DWM1000...\r\n");
    uint8_t resetData = 0x00;
    DWM1000_WriteReg(DWM1000_SYS_CTRL, 0, &resetData, 1);
    HAL_Delay(10);  // 增加复位等待时间
    
    // 基本配置 - 带故障重试
    config_retry = 0;
    while (config_retry < 3) {
        // 配置通道 (通道5, 6.5GHz)
        UART_Print("[UWB] Configuring channel...\r\n");
        uint8_t chanConfig = 0x05;
        DWM1000_WriteReg(DWM1000_CHAN_CTRL, 0, &chanConfig, 1);
        HAL_Delay(5);
        
        // 验证配置是否成功
        uint8_t readChan = 0;
        DWM1000_ReadReg(DWM1000_CHAN_CTRL, 0, &readChan, 1);
        if (readChan != chanConfig) {
            sprintf(uart_buffer, "[UWB] Channel config verification failed: wrote 0x%02X, read 0x%02X\r\n", 
                    chanConfig, readChan);
            UART_Print(uart_buffer);
            config_retry++;
            HAL_Delay(50);
            continue;
        }
        
        // 配置TX功率
        UART_Print("[UWB] Configuring TX power...\r\n");
        uint8_t txPower[4] = {0x75, 0x85, 0x75, 0x85};  // 标准功率设置
        DWM1000_WriteReg(DWM1000_TX_POWER, 0, txPower, 4);
        HAL_Delay(5);
        
        // 配置TX帧控制 (标准前导码，数据率6.8Mbps)
        UART_Print("[UWB] Configuring TX frame control...\r\n");
        uint8_t txFctrl[5] = {0x0C, 0x00, 0x08, 0x00, 0x00};
        DWM1000_WriteReg(DWM1000_TX_FCTRL, 0, txFctrl, 5);
        HAL_Delay(5);
        
        // 读回TX帧控制寄存器进行验证
        uint8_t readTxFctrl[5] = {0};
        DWM1000_ReadReg(DWM1000_TX_FCTRL, 0, readTxFctrl, 5);
        
        if (readTxFctrl[0] != txFctrl[0] || readTxFctrl[1] != txFctrl[1]) {
            UART_Print("[UWB] TX frame control verification failed\r\n");
            config_retry++;
            HAL_Delay(50);
            continue;
        }
        
        // 配置成功，跳出循环
        break;
    }
    
    if (config_retry >= 3) {
        UART_Print("[UWB] Configuration failed after multiple retries\r\n");
        return 0;
    }
    
    // 额外配置 - 设置接收超时
    UART_Print("[UWB] Setting RX timeout...\r\n");
    uint8_t rxTimeout[2] = {0x0D, 0x0A}; // 约10ms超时
    DWM1000_WriteReg(DWM1000_RX_FWTO, 0, rxTimeout, 2);
    
    // 清除所有状态标志
    uint8_t sysstatus[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    DWM1000_WriteReg(DWM1000_SYS_STATUS, 0, sysstatus, 4);
    
    UART_Print("[UWB] DWM1000 initialized successfully\r\n");
    UART_Print("[UWB] Initialization Complete\r\n\r\n");
    
    return 1;
}

/* Configure DWM1000 for transmission */
uint8_t DWM1000_ConfigForTx(void) {
    uint8_t sysctrl[4] = {0};
    
    // Clear any pending status flags
    uint8_t sysstatus[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    DWM1000_WriteReg(DWM1000_SYS_STATUS, 0, sysstatus, 4);
    
    // Disable receiver if active
    sysctrl[0] = DWM1000_SYS_CTRL_TRXOFF;
    DWM1000_WriteReg(DWM1000_SYS_CTRL, 0, sysctrl, 1);
    
    return 1;
}

/* Configure DWM1000 for reception */
uint8_t DWM1000_ConfigForRx(void) {
    uint8_t sysctrl[4] = {0};
    
    // Clear any pending status flags
    uint8_t sysstatus[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    DWM1000_WriteReg(DWM1000_SYS_STATUS, 0, sysstatus, 4);
    
    // Enable receiver
    sysctrl[1] = (DWM1000_SYS_CTRL_RXENAB >> 8);
    DWM1000_WriteReg(DWM1000_SYS_CTRL, 0, sysctrl, 2);
    
    return 1;
}

/* Send data using DWM1000 */
void DWM1000_SendData(uint8_t *data, uint16_t len) {
    uint8_t sysctrl[4] = {0};
    
    // Configure for TX
    DWM1000_ConfigForTx();
    
    // Write data to TX buffer
    DWM1000_WriteReg(DWM1000_TX_BUFFER, 0, data, len);
    
    // Update frame length in TX_FCTRL
    uint8_t txfctrl[2];
    DWM1000_ReadReg(DWM1000_TX_FCTRL, 0, txfctrl, 2);
    txfctrl[0] = (txfctrl[0] & 0xFC) | ((len + 2) & 0x03);
    txfctrl[1] = (len + 2) >> 2;
    DWM1000_WriteReg(DWM1000_TX_FCTRL, 0, txfctrl, 2);
    
    // Start transmission
    sysctrl[0] = DWM1000_SYS_CTRL_TXSTRT;
    DWM1000_WriteReg(DWM1000_SYS_CTRL, 0, sysctrl, 1);
    
    // Wait for transmission to complete (poll status register)
    uint8_t status[4] = {0};
    int timeout = 0;
    while (!(status[0] & (DWM1000_SYS_STATUS_TXFRS >> 0)) && timeout < 100) {
        DWM1000_ReadReg(DWM1000_SYS_STATUS, 0, status, 4);
        HAL_Delay(1);
        timeout++;
    }
    
    // Clear TX completion flag
    status[0] = DWM1000_SYS_STATUS_TXFRS;
    DWM1000_WriteReg(DWM1000_SYS_STATUS, 0, status, 4);
}

/* Receive data using DWM1000 */
uint16_t DWM1000_ReceiveData(uint8_t *data) {
    uint8_t status[4] = {0};
    uint8_t rxinfo[4] = {0};
    uint16_t frameLen = 0;
    int timeout = 0;
    
    // Configure for RX
    DWM1000_ConfigForRx();
    
    // Wait for receive frame complete
    while (!(status[0] & (DWM1000_SYS_STATUS_RXFCG >> 0)) && timeout < 300) {
        DWM1000_ReadReg(DWM1000_SYS_STATUS, 0, status, 4);
        HAL_Delay(10);
        timeout++;
    }
    
    if (timeout >= 300) {
        UART_Print("DWM1000 RX timeout\r\n");
        return 0;
    }
    
    // Get the frame info - frame length
    DWM1000_ReadReg(DWM1000_RX_FINFO, 0, rxinfo, 4);
    frameLen = rxinfo[0] & 0x7F;
    frameLen += (rxinfo[1] & 0x3F) << 7;
    
    if (frameLen > 0) {
        // Read the received data
        DWM1000_ReadReg(DWM1000_RX_BUFFER, 0, data, frameLen);
        
        // Clear reception flag
        status[0] = DWM1000_SYS_STATUS_RXFCG;
        DWM1000_WriteReg(DWM1000_SYS_STATUS, 0, status, 4);
    }
    
    return frameLen;
}



/* Helper function to test SPI device ID read with specific mode */
uint8_t TestSPIReadDeviceID(const char* mode_name) {
    uint8_t header = DWM1000_DEV_ID | DWM1000_READ;
    uint8_t data[4] = {0};
    uint32_t deviceId = 0;
    HAL_StatusTypeDef status;
    
    sprintf(uart_buffer, "[DIAG] Testing %s\r\n", mode_name);
    UART_Print(uart_buffer);
    HAL_Delay(50);
    
    // 确保CS引脚初始为高电平
    DWM1000_CS_High();
    HAL_Delay(5);
    
    // 拉低CS引脚
    DWM1000_CS_Low();
    HAL_Delay(2);
    
    // 发送读取命令
    status = HAL_SPI_Transmit(&hspi2, &header, 1, 100);
    if (status != HAL_OK) {
        sprintf(uart_buffer, "[DIAG] %s: Command TX failed with status %d\r\n", mode_name, status);
        UART_Print(uart_buffer);
        DWM1000_CS_High();
        return 0;
    }
    
    // 字节到字节读取设备ID
    for (int i = 0; i < 4; i++) {
        uint8_t dummy = 0x00;
        status = HAL_SPI_TransmitReceive(&hspi2, &dummy, &data[i], 1, 50);
        if (status != HAL_OK) {
            sprintf(uart_buffer, "[DIAG] %s: Byte %d RX failed with status %d\r\n", mode_name, i, status);
            UART_Print(uart_buffer);
            // 继续尝试
        }
    }
    
    // 拉高CS引脚
    DWM1000_CS_High();
    HAL_Delay(5);
    
    // 输出接收到的字节
    sprintf(uart_buffer, "[DIAG] %s: Received bytes: 0x%02X 0x%02X 0x%02X 0x%02X\r\n", 
            mode_name, data[0], data[1], data[2], data[3]);
    UART_Print(uart_buffer);
    
    // 检查不同的字节顺序
    uint32_t ids[4];
    ids[0] = ((uint32_t)data[3] << 24) | ((uint32_t)data[2] << 16) | ((uint32_t)data[1] << 8) | data[0];
    ids[1] = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) | data[3];
    ids[2] = ((uint32_t)data[1] << 24) | ((uint32_t)data[0] << 16) | ((uint32_t)data[3] << 8) | data[2];
    ids[3] = ((uint32_t)data[2] << 24) | ((uint32_t)data[3] << 16) | ((uint32_t)data[0] << 8) | data[1];
    
    for (int i = 0; i < 4; i++) {
        sprintf(uart_buffer, "[DIAG] %s: ID combination %d: 0x%08lX\r\n", mode_name, i, ids[i]);
        UART_Print(uart_buffer);
        
        if (ids[i] == DWM1000_DEVICE_ID) {
            sprintf(uart_buffer, "[DIAG] %s: Found VALID device ID in combination %d! ✓\r\n", mode_name, i);
            UART_Print(uart_buffer);
            return 1;
        }
    }
    
    // 还要检查其他可能正确的值（字节顺序互换）
    if (ids[0] == 0x30010ADE || ids[1] == 0x30010ADE || 
        ids[2] == 0x30010ADE || ids[3] == 0x30010ADE) {
        UART_Print("[DIAG] Found alternative valid device ID (DECA with swapped bytes) ✓\r\n");
        return 1;
    }
    
    UART_Print("[DIAG] No valid device ID found in any byte combination ✗\r\n");
    return 0;
}


