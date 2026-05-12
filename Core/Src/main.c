#include "main.h"
#include "spi.h"
#include "gpio.h"
#include "usart.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include "sensor_config.h"
#include "dwm1000.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "node_config.h"

// 互斥量句柄
SemaphoreHandle_t spiMutex;
SemaphoreHandle_t uartMutex;

// 任务句柄
TaskHandle_t lsmTaskHandle;
TaskHandle_t bmpTaskHandle;
TaskHandle_t uartTaskHandle;
TaskHandle_t uwbTaskHandle;

// 函数原型声明
static uint16_t Read16BitReg(uint8_t reg);
static void Write16BitReg(uint8_t reg, uint16_t value);
static uint32_t Read32BitReg(uint8_t reg);
static void Write32BitReg(uint8_t reg, uint32_t value);

typedef struct {
    float temperature_c;
    float pressure_hpa;
} BMP388_data;

/* BMP388初始化函数 */
uint8_t BMP388_Init(void)
{
    uint8_t chip_id;
    char buf[64];
    int retry = 0;
	

	
    /* 软复位 */
    BMP388_WriteReg(BMP3_REG_CMD, 0xB6);
	HAL_Delay(10);
	


	BMP388_WriteReg(BMP388_IF_CONF,0x00);
	HAL_Delay(10);
    
    /* Multiple attempts to read chip ID */
    for (retry = 0; retry < 5; retry++) {
        chip_id = BMP388_ReadReg(BMP3_REG_CHIP_ID);
		HAL_Delay(10);
        sprintf(buf, "BMP388 ChipID: 0x%02X (expected 0x50), attempt %d\r\n", chip_id, retry+1);
        UART_Print(buf);
        
        if (chip_id == 0x50) {
            break;
        }
        
    }
    
    if (chip_id != 0x50) {
        UART_Print("BMP388 ID mismatch, trying all SPI modes...\r\n");
        if (!BMP388_TryAllSPIModes()) {
            UART_Print("Failed to communicate with BMP388\r\n");
            return 0;
        }
    }
    
    /* Set to sleep mode for configuration */
    BMP388_WriteReg(BMP3_REG_PWR_CTRL, 0x00);
	HAL_Delay(10);
    
    /* Configure oversampling */
    BMP388_WriteReg(BMP3_REG_OSR, 0x02); /* Press x2, Temp x2 oversampling */
	HAL_Delay(20);
    
    /* Configure output data rate */
    BMP388_WriteReg(BMP3_REG_ODR, 0x03); /* ODR 50Hz */
	HAL_Delay(10);
    /* Configure IIR filter */
    BMP388_WriteReg(BMP3_REG_CONFIG, 0x02); /* IIR filter coefficient 2 */
	HAL_Delay(10);
		
    /* Enable pressure and temperature measurements, set normal mode */
    BMP388_WriteReg(BMP3_REG_PWR_CTRL, 0x33); /* Normal mode, pressure and temperature enabled */
	HAL_Delay(10);
    
    UART_Print("BMP388 initialization completed\r\n");
    return 1;
}

/* 尝试不同的SPI模式 */
uint8_t BMP388_TryAllSPIModes(void)
{
    uint8_t modes[4][2] = {
        {SPI_POLARITY_LOW, SPI_PHASE_1EDGE},   /* 模式0: CPOL=0, CPHA=0 */
        {SPI_POLARITY_LOW, SPI_PHASE_2EDGE},   /* 模式1: CPOL=0, CPHA=1 */
        {SPI_POLARITY_HIGH, SPI_PHASE_1EDGE},  /* 模式2: CPOL=1, CPHA=0 */
        {SPI_POLARITY_HIGH, SPI_PHASE_2EDGE}   /* 模式3: CPOL=1, CPHA=1 */
    };
    uint8_t i, chip_id;
    char buf[64];
    
    for (i = 0; i < 4; i++) {
        /* 配置SPI模式 */
        HAL_SPI_DeInit(&hspi1);
        hspi1.Init.CLKPolarity = modes[i][0];
        hspi1.Init.CLKPhase = modes[i][1];
        hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128; /* 低速 */
        HAL_SPI_Init(&hspi1);
        
        sprintf(buf, "Trying SPI Mode %d (CPOL=%d, CPHA=%d):\r\n", 
                i, modes[i][0] == SPI_POLARITY_HIGH ? 1 : 0,
                modes[i][1] == SPI_PHASE_2EDGE ? 1 : 0);
        UART_Print(buf);
        
        xSemaphoreTake(spiMutex, portMAX_DELAY);
        
        /* 确保CS引脚初始状态为高 */
        HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_RESET);
        for(volatile int i=0; i<100; i++) __NOP();
        
        /* 拉低CS引脚开始传输 */
        HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_RESET);
        HAL_Delay(1);
        
        /* 发送读取芯片ID命令 */
        uint8_t txByte = 0x80; /* 0x00 | 0x80 (读位) */
        uint8_t rxByte = 0;
        HAL_SPI_TransmitReceive(&hspi1, &txByte, &rxByte, 1, HAL_MAX_DELAY);
        
        /* 发送dummy字节并接收ID */
        txByte = 0x00;
        HAL_SPI_TransmitReceive(&hspi1, &txByte, &chip_id, 1, HAL_MAX_DELAY);
        
        /* 拉高CS引脚结束传输 */
        HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
        HAL_Delay(1);
        
        xSemaphoreGive(spiMutex);
        
        sprintf(buf, "  Read ID: 0x%02X\r\n", chip_id);
        UART_Print(buf);
        
        if (chip_id == 0x50) {
            sprintf(buf, "Found correct SPI mode! Mode %d\r\n", i);
            UART_Print(buf);
            return 1;
        }
    }
    
    UART_Print("No valid SPI mode found\r\n");
    return 0;
}

/* UART打印函数 */
void UART_Print(const char* str)
{
    xSemaphoreTake(uartMutex, portMAX_DELAY);
    HAL_UART_Transmit(&huart3, (uint8_t*)str, strlen(str), HAL_MAX_DELAY);
    xSemaphoreGive(uartMutex);
}

/* SPI通信函数 - BMP388读寄存器 */
static uint8_t BMP388_ReadReg(uint8_t reg)
{
    uint8_t txData[2] = {reg | 0x80, 0x00};
    uint8_t rxData[2] = {0};

    xSemaphoreTake(spiMutex, portMAX_DELAY);
    
    /* SPI配置 */
    HAL_SPI_DeInit(&hspi1);
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    HAL_SPI_Init(&hspi1);
    
    /* 确保CS引脚初始状态为高 */
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
		HAL_Delay(1);
		
//////	HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_SET);
//////	HAL_Delay(1);
//////    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_SET);
//////    HAL_Delay(1);
		
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    		
    HAL_SPI_TransmitReceive(&hspi1, txData, rxData, 2, HAL_MAX_DELAY);
		
		HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
    xSemaphoreGive(spiMutex);

    return rxData[1];
}

/* SPI通信函数 - BMP388写寄存器 */
static void BMP388_WriteReg(uint8_t reg, uint8_t data)
{
    uint8_t txData[2] = {reg & 0x7F, data};

    xSemaphoreTake(spiMutex, portMAX_DELAY);
    
    /* SPI配置 */
    HAL_SPI_DeInit(&hspi1);
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    HAL_SPI_Init(&hspi1);
    
    /* 确保CS引脚初始状态为高 */
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
	HAL_Delay(1);
//	HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_SET);
//	HAL_Delay(1);
//    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_SET);
//    HAL_Delay(1);
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    
    HAL_SPI_Transmit(&hspi1, txData, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
    
    xSemaphoreGive(spiMutex);
}

/* SPI通信函数 - BMP388多字节读取 */
static void BMP388_ReadRegs(uint8_t reg, uint8_t *data, uint8_t len)
{
    uint8_t txByte = reg | 0x80;
    uint8_t rxByte = 0;
    
    xSemaphoreTake(spiMutex, portMAX_DELAY);
    
    /* SPI配置 */
    HAL_SPI_DeInit(&hspi1);
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    HAL_SPI_Init(&hspi1);
    
    /* 确保CS引脚初始状态为高 */
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_SET);
	HAL_Delay(1);
    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    
    /* 发送读取控制字节 */
    HAL_SPI_TransmitReceive(&hspi1, &txByte, &rxByte, 1, HAL_MAX_DELAY);
    
    /* 发送dummy字节并接收多个数据字节 */
    txByte = 0x00;
    for(uint8_t i = 0; i < len; i++) {
        HAL_SPI_TransmitReceive(&hspi1, &txByte, &data[i], 1, HAL_MAX_DELAY);
    }
    
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
    
    xSemaphoreGive(spiMutex);
}

/* 简单的数据转换函数 */
float BMP388_SimpleTemperature(uint32_t raw_temp)
{
    /* 简单线性映射：0-16777215 (0xFFFFFF) 映射到 -40到85摄氏度 */
    if (raw_temp == 0 || raw_temp == 0xFFFFFF) {
        return 25.0f; /* 返回室温作为默认值 */
    }
    
    return -40.0f + (raw_temp * 125.0f) / 16777215.0f;
}

float BMP388_SimplePressure(uint32_t raw_press)
{
    /* 简单线性映射：0-16777215 (0xFFFFFF) 映射到 300-1100 hPa */
    if (raw_press == 0 || raw_press == 0xFFFFFF) {
        return 1013.25f; /* 返回标准大气压作为默认值 */
    }
    
    return 300.0f + (raw_press * 800.0f) / 16777215.0f;
}

/* BMP388传感器任务 */
void BMP388_Task(void* argument)
{
    uint8_t data[6] = {0};
    uint32_t press_raw, temp_raw;
    BMP388_data sensor_data;
    char buf[256];
    uint8_t chip_id;
    uint8_t isInitialized = 0;
    
    vTaskDelay(pdMS_TO_TICKS(1000)); /* 延长启动等待时间，让LSM9DS1先初始化 */
    UART_Print("BMP388 Task Started...\r\n");
    
    /* 初始化BMP388 */
    if (!BMP388_Init()) {
        UART_Print("BMP388 initialization failed! Check hardware connections.\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    } else {
        isInitialized = 1;
    }
    
    /* 主循环 */
    while(1) {
        if (isInitialized) {
            /* 读取原始数据 */
            BMP388_ReadRegs(BMP3_REG_DATA, data, 6);
            
            /* 解析原始数据 */
            press_raw = (uint32_t)data[2] << 16 | (uint32_t)data[1] << 8 | data[0];
            temp_raw = (uint32_t)data[5] << 16 | (uint32_t)data[4] << 8 | data[3];
            
            /* 计算温度和压力 */
            sensor_data.temperature_c = BMP388_SimpleTemperature(temp_raw);
            sensor_data.pressure_hpa = BMP388_SimplePressure(press_raw);
            
            /* 打印数据 */
            sprintf(buf, "Temperature: %.2f C\r\n", sensor_data.temperature_c);
            UART_Print(buf);
            
            sprintf(buf, "Pressure: %.2f hPa\r\n", sensor_data.pressure_hpa);
            UART_Print(buf);
            
            UART_Print("\r\n"); // 添加空行分隔数据组
            
            /* 检查传感器通信状态 */
            chip_id = BMP388_ReadReg(BMP3_REG_CHIP_ID);
            if (chip_id != 0x50) {
                isInitialized = 0;
                if (BMP388_Init()) {
                    isInitialized = 1;
                }
            }
        } else {
            if (BMP388_Init()) {
                isInitialized = 1;
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
/* Default communication configuration. We use here EVK1000's default mode (mode 3). */
static dwt_config_t config = {
    2,               /* Channel number. */
    DWT_PRF_64M,     /* Pulse repetition frequency. */
    DWT_PLEN_1024,   /* Preamble length. Used in TX only. */
    DWT_PAC32,       /* Preamble acquisition chunk size. Used in RX only. */
    9,               /* TX preamble code. Used in TX only. */
    9,               /* RX preamble code. Used in RX only. */
    1,               /* 0 to use standard SFD, 1 to use non-standard SFD. */
    DWT_BR_110K,     /* Data rate. */
    DWT_PHRMODE_STD, /* PHY header mode. */
    (1025 + 64 - 32) /* SFD timeout (preamble length + 1 + SFD length - PAC size). Used in RX only. */
};

extern int tx_example_application_entry(void);
extern int rx_example_application_entry(void);
extern int ds_twr_anchor_responder_example_application_entry(void);
extern int ds_twr_anchor_example_application_entry(void);
extern int ds_twr_rtls_tag_example_application_entry(void);

void TEST_Task(void* argument)
{
	char buf[128];
	
		reset_DW1000();

		spi_set_rate_low();
		
		   // 初始化DWM1000的CS引脚
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    /* 使能GPIOE时钟 */
    __HAL_RCC_GPIOE_CLK_ENABLE();
    
    /* 配置CS引脚为输出 */
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    
    /* 初始状态为高电平（非选中） */
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);
    

	UART_Print("DW1000 UWB ic port on BearPi board By Mculover666\r\n");
#if RTLS_ROLE == RTLS_ROLE_ANCHOR_INITIATOR
	ds_twr_anchor_example_application_entry();
#elif RTLS_ROLE == RTLS_ROLE_TAG
	ds_twr_rtls_tag_example_application_entry();
#else
	ds_twr_anchor_responder_example_application_entry();
#endif
		
}
int main(void) {
    HAL_Init();
    SystemClock_Config();
    
    // 初始化外设
    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_SPI2_Init();  // 初始化SPI2
    MX_USART3_UART_Init();
    
    // 先将所有CS引脚置高
    HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BMP388_CS_PORT, BMP388_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);  // DWM1000 CS引脚
    HAL_Delay(100);  
    
    // 创建互斥量
    spiMutex = xSemaphoreCreateMutex();
    uartMutex = xSemaphoreCreateMutex();
    
    if(spiMutex == NULL || uartMutex == NULL) {
        Error_Handler();
    }
    
    // 创建任务 - 确保堆栈足够大，优先级合理分配
    BaseType_t xReturned;
		
    // 创建LSM9DS1任务
//    xReturned = xTaskCreate(LSM9DS1_Task, "LSM9DS1", 1024, NULL, 2, &lsmTaskHandle);
//    if (xReturned != pdPASS) {
//        UART_Print("Failed to create LSM9DS1 task!\r\n");
//        Error_Handler();
//    }
    
    // 创建BMP388任务，优先级低于LSM9DS1任务
//    xReturned = xTaskCreate(BMP388_Task, "BMP388", 1024, NULL, 1, &bmpTaskHandle);
//    if (xReturned != pdPASS) {
//        UART_Print("Failed to create BMP388 task!\r\n");
//        Error_Handler();
//    }
    
    // 创建UWB任务，优先级为3，比其他任务高
//    xReturned = xTaskCreate(UWB_Task, "UWB", 1024, NULL, 3, &uwbTaskHandle);
//    if (xReturned != pdPASS) {
//        UART_Print("Failed to create UWB task!\r\n");
//        Error_Handler();
//    }
    
		 // 创建TEST任务，优先级为3，比其他任务高
		  xReturned = xTaskCreate(TEST_Task, "TEST", 1024, NULL, 3, &uwbTaskHandle);
    if (xReturned != pdPASS) {
        UART_Print("Failed to create test task!\r\n");
        Error_Handler();
    }
		
    UART_Print("All tasks created successfully\r\n");
    
    // 启动调度器
    vTaskStartScheduler();
    
    // 如果程序执行到这里，说明出错了
    UART_Print("Scheduler failed to start!\r\n");
    
    while(1) {
        // 不应该到达这里
    }
}

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1) {
        HAL_IncTick();
    }
}
void Error_Handler(void) {
    __disable_irq();
    while (1) {
    }
}

/* LSM9DS1 SPI通信函数 */
static uint8_t SPI_Read_XG(uint8_t reg) {
    uint8_t txData[2] = {reg | 0x80, 0x00};
    uint8_t rxData[2] = {0};

    xSemaphoreTake(spiMutex, portMAX_DELAY);
    
    /* SPI配置 */
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64; /* 降低速度提高稳定性 */
    HAL_SPI_Init(&hspi1);
    
    /* 确保CS引脚初始状态为高 */
    HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    
    HAL_SPI_TransmitReceive(&hspi1, txData, rxData, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_SET);
    
    xSemaphoreGive(spiMutex);

    return rxData[1];
}


static void SPI_Write_XG(uint8_t reg, uint8_t data) {
    uint8_t txData[2] = {reg & 0x7F, data};

    xSemaphoreTake(spiMutex, portMAX_DELAY);
    
    /* SPI配置 */
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64; /* 降低速度提高稳定性 */
    HAL_SPI_Init(&hspi1);
    
    /* 同样确保先置高再置低 */
    HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    
    HAL_SPI_Transmit(&hspi1, txData, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(LSM9DS1_XG_CS_PORT, LSM9DS1_XG_CS_PIN, GPIO_PIN_SET);
    
    xSemaphoreGive(spiMutex);
}

static uint8_t SPI_Read_M(uint8_t reg) {
    uint8_t txData[2] = {reg | 0x80, 0x00};
    uint8_t rxData[2] = {0};

    xSemaphoreTake(spiMutex, portMAX_DELAY);
    
    /* SPI配置 - 磁力计可能需要不同的SPI模式 */
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;  /* 磁力计部分可能使用模式3 */
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
    HAL_SPI_Init(&hspi1);
    
    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    
    HAL_SPI_TransmitReceive(&hspi1, txData, rxData, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_SET);
    
    xSemaphoreGive(spiMutex);

    return rxData[1];
}

static void SPI_Write_M(uint8_t reg, uint8_t data) {
    uint8_t txData[2] = {reg & 0x7F, data};

    xSemaphoreTake(spiMutex, portMAX_DELAY);
    

    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;  
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
    HAL_SPI_Init(&hspi1);
    
    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    
    HAL_SPI_Transmit(&hspi1, txData, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(LSM9DS1_M_CS_PORT, LSM9DS1_M_CS_PIN, GPIO_PIN_SET);
    
    xSemaphoreGive(spiMutex);
}

/* LSM9DS1初始化函数 */
uint8_t LSM9DS1_Init(void) {
    uint8_t whoAmI_XG, whoAmI_M;
    char buf[64];
    
    /* Read WHO_AM_I register to check device ID */
    whoAmI_XG = SPI_Read_XG(LSM9DS1_WHO_AM_I);
    whoAmI_M = SPI_Read_M(LSM9DS1_WHO_AM_I_M);
    
    sprintf(buf, "LSM9DS1 WHO_AM_I: XG=0x%02X (exp 0x68), M=0x%02X (exp 0x3D)\r\n", 
            whoAmI_XG, whoAmI_M);
    UART_Print(buf);
    
    if (whoAmI_XG != 0x68 || whoAmI_M != 0x3D) {
        UART_Print("LSM9DS1 ID mismatch, check connections\r\n");
        return 0;
    }
    
    /* Initialize accelerometer and gyroscope part */
    /* CTRL_REG1_G (Default value: 0x00) - Gyroscope control */
    SPI_Write_XG(LSM9DS1_CTRL_REG1_G, 0x60); 
    
    /* CTRL_REG6_XL (Default value: 0x00) - Accelerometer control */
    SPI_Write_XG(LSM9DS1_CTRL_REG6_XL, 0x60); 
    
    /* CTRL_REG8 (Default value: 0x04) */
    SPI_Write_XG(LSM9DS1_CTRL_REG8, 0x04);    /* BOOT bit set */
    
    /* Initialize magnetometer part */
    /* CTRL_REG1_M (Default value: 0x10) */
    SPI_Write_M(LSM9DS1_CTRL_REG1_M, 0x1C);   /* Temp comp enable, medium performance, 80 Hz */
    
    /* CTRL_REG2_M (Default value: 0x00) */
    SPI_Write_M(LSM9DS1_CTRL_REG2_M, 0x00);   /* ±4 gauss */
    
    /* CTRL_REG3_M (Default value: 0x03) */
    SPI_Write_M(LSM9DS1_CTRL_REG3_M, 0x00);   /* Continuous conversion mode */
    
    UART_Print("LSM9DS1 initialization completed\r\n");
    return 1;
}

/* LSM9DS1传感器读取函数 */
void LSM9DS1_ReadAccel(int16_t *x, int16_t *y, int16_t *z) {
    uint8_t xL = SPI_Read_XG(LSM9DS1_OUT_X_L_XL);
    uint8_t xH = SPI_Read_XG(LSM9DS1_OUT_X_H_XL);
    uint8_t yL = SPI_Read_XG(LSM9DS1_OUT_Y_L_XL);
    uint8_t yH = SPI_Read_XG(LSM9DS1_OUT_Y_H_XL);
    uint8_t zL = SPI_Read_XG(LSM9DS1_OUT_Z_L_XL);
    uint8_t zH = SPI_Read_XG(LSM9DS1_OUT_Z_H_XL);
    
    *x = (int16_t)(xH << 8 | xL);
    *y = (int16_t)(yH << 8 | yL);
    *z = (int16_t)(zH << 8 | zL);
}

void LSM9DS1_ReadGyro(int16_t *x, int16_t *y, int16_t *z) {
    uint8_t xL = SPI_Read_XG(LSM9DS1_OUT_X_L_G);
    uint8_t xH = SPI_Read_XG(LSM9DS1_OUT_X_H_G);
    uint8_t yL = SPI_Read_XG(LSM9DS1_OUT_Y_L_G);
    uint8_t yH = SPI_Read_XG(LSM9DS1_OUT_Y_H_G);
    uint8_t zL = SPI_Read_XG(LSM9DS1_OUT_Z_L_G);
    uint8_t zH = SPI_Read_XG(LSM9DS1_OUT_Z_H_G);
    
    *x = (int16_t)(xH << 8 | xL);
    *y = (int16_t)(yH << 8 | yL);
    *z = (int16_t)(zH << 8 | zL);
}

void LSM9DS1_ReadMag(int16_t *x, int16_t *y, int16_t *z) {
    uint8_t xL = SPI_Read_M(LSM9DS1_OUT_X_L_M);
    uint8_t xH = SPI_Read_M(LSM9DS1_OUT_X_H_M);
    uint8_t yL = SPI_Read_M(LSM9DS1_OUT_Y_L_M);
    uint8_t yH = SPI_Read_M(LSM9DS1_OUT_Y_H_M);
    uint8_t zL = SPI_Read_M(LSM9DS1_OUT_Z_L_M);
    uint8_t zH = SPI_Read_M(LSM9DS1_OUT_Z_H_M);
    
    *x = (int16_t)(xH << 8 | xL);
    *y = (int16_t)(yH << 8 | yL);
    *z = (int16_t)(zH << 8 | zL);
}

typedef struct {
    float accelX_mg;
    float accelY_mg;
    float accelZ_mg;
    float gyroX_dps;
    float gyroY_dps;
    float gyroZ_dps;
    float magX_mgauss;
    float magY_mgauss;
    float magZ_mgauss;
} LSM9DS1_data;

void LSM9DS1_Task(void* argument) {
    int16_t accel_x, accel_y, accel_z;
    int16_t gyro_x, gyro_y, gyro_z;
    int16_t mag_x, mag_y, mag_z;
    char buf[128];
    uint8_t isInitialized = 0;
    


    
    vTaskDelay(pdMS_TO_TICKS(500));
    UART_Print("LSM9DS1 Task Started...\r\n");
    vTaskDelay(pdMS_TO_TICKS(500));
    /* 初始化LSM9DS1 */
    if (!LSM9DS1_Init()) {
        UART_Print("LSM9DS1 initialization failed! Check hardware connections.\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    } else {
        isInitialized = 1;
    }
    
    /* 主循环 */
    while(1) {
        if (isInitialized) {
            /* 读取原始数据 */
            LSM9DS1_ReadAccel(&accel_x, &accel_y, &accel_z);
            LSM9DS1_ReadGyro(&gyro_x, &gyro_y, &gyro_z);
            LSM9DS1_ReadMag(&mag_x, &mag_y, &mag_z);
            
            /* 将原始数据转换为物理量 */
            float accel_x_mg = accel_x * ACCEL_SENSITIVITY;
            float accel_y_mg = accel_y * ACCEL_SENSITIVITY;
            float accel_z_mg = accel_z * ACCEL_SENSITIVITY;
            
            float gyro_x_dps = gyro_x * GYRO_SENSITIVITY ;
            float gyro_y_dps = gyro_y * GYRO_SENSITIVITY ;
            float gyro_z_dps = gyro_z * GYRO_SENSITIVITY ;
            
            float mag_x_mgauss = mag_x * MAG_SENSITIVITY;
            float mag_y_mgauss = mag_y * MAG_SENSITIVITY;
            float mag_z_mgauss = mag_z * MAG_SENSITIVITY;
            

            sprintf(buf, "AccelX: %.2f mg, Y: %.2f mg, Z: %.2f mg\r\n", 
                    accel_x_mg, accel_y_mg, accel_z_mg);
            UART_Print(buf);
            
            sprintf(buf, "GyroX: %.2f dps, Y: %.2f dps, Z: %.2f dps\r\n", 
                    gyro_x_dps, gyro_y_dps, gyro_z_dps);
            UART_Print(buf);
            
            sprintf(buf, "MagX: %.2f mG, Y: %.2f mG, Z: %.2f mG\r\n", 
                    mag_x_mgauss, mag_y_mgauss, mag_z_mgauss);
            UART_Print(buf);
            
            UART_Print("\r\n"); // 添加空行分隔数据组
            
            /* 检查传感器通信状态 */
            uint8_t whoAmI_XG = SPI_Read_XG(LSM9DS1_WHO_AM_I);
            uint8_t whoAmI_M = SPI_Read_M(LSM9DS1_WHO_AM_I_M);
            
            if (whoAmI_XG != 0x68 || whoAmI_M != 0x3D) {
                isInitialized = 0;
                if (LSM9DS1_Init()) {
                    isInitialized = 1;
                }
            }
        } else {
            if (LSM9DS1_Init()) {
                isInitialized = 1;
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* 读取16位寄存器 */
static uint16_t Read16BitReg(uint8_t reg)
{
    uint8_t data[2] = {0};
    DWM1000_ReadReg(reg, 0, data, 2);
    return ((uint16_t)data[1] << 8) | data[0];
}

/* 写入16位寄存器 */
static void Write16BitReg(uint8_t reg, uint16_t value)
{
    uint8_t data[2];
    data[0] = value & 0xFF;
    data[1] = (value >> 8) & 0xFF;
    DWM1000_WriteReg(reg, 0, data, 2);
}

/* 读取32位寄存器 */
static uint32_t Read32BitReg(uint8_t reg)
{
    uint8_t data[4] = {0};
    DWM1000_ReadReg(reg, 0, data, 4);
    return ((uint32_t)data[3] << 24) | ((uint32_t)data[2] << 16) | ((uint32_t)data[1] << 8) | data[0];
}

/* 写入32位寄存器 */
static void Write32BitReg(uint8_t reg, uint32_t value)
{
    uint8_t data[4];
    data[0] = value & 0xFF;
    data[1] = (value >> 8) & 0xFF;
    data[2] = (value >> 16) & 0xFF;
    data[3] = (value >> 24) & 0xFF;
    DWM1000_WriteReg(reg, 0, data, 4);
}


