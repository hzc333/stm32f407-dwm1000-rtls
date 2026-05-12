#ifndef __DWM1000_H
#define __DWM1000_H

#include "main.h"
#include "spi_my.h"

/* DWM1000 GPIO Pins Definitions */
#define DWM1000_CS_PIN         GPIO_PIN_8
#define DWM1000_CS_PORT        GPIOE
/*
    IRQ --------------> PC3  
*/
#define DWM1000_IRQn_TYPE		EXTI3_IRQn  
#define DWM1000_IRQ_PORT		  	GPIOC       
#define DWM1000_IRQ_PIN			GPIO_PIN_3  
/*
	CS <-------------  PA4
	RST <------------- PB9
	WAKEUP <---------- PA8
*/
#define DWM1000_CS_PORT			GPIOE
#define DWM1000_CS_PIN			GPIO_PIN_8
#define DWM1000_RST_PORT			GPIOC
#define DWM1000_RST_PIN			GPIO_PIN_13
#define DWM1000_WAKEUP_PORT		GPIOC
#define DWM1000_WAKEUP_PIN		GPIO_PIN_14

/* DWM1000 Registers Definitions */
#define DWM1000_DEV_ID            0x00
#define DWM1000_EUI               0x01
#define DWM1000_PANADR            0x03
#define DWM1000_SYS_CFG           0x04
#define DWM1000_SYS_TIME          0x06
#define DWM1000_TX_FCTRL          0x08
#define DWM1000_TX_BUFFER         0x09
#define DWM1000_DX_TIME           0x0A
#define DWM1000_RX_FWTO           0x0C
#define DWM1000_SYS_CTRL          0x0D
#define DWM1000_SYS_MASK          0x0E
#define DWM1000_SYS_STATUS        0x0F
#define DWM1000_RX_FINFO          0x10
#define DWM1000_RX_BUFFER         0x11
#define DWM1000_RX_FQUAL          0x12
#define DWM1000_RX_TTCKI          0x13
#define DWM1000_RX_TTCKO          0x14
#define DWM1000_RX_TIME           0x15
#define DWM1000_TX_TIME           0x17
#define DWM1000_TX_ANTD           0x18
#define DWM1000_ACK_RESP_T        0x1A
#define DWM1000_TX_POWER          0x1E
#define DWM1000_CHAN_CTRL         0x1F
#define DWM1000_USR_SFD           0x21

/* DWM1000 Register Read/Write Bit Masks */
#define DWM1000_WRITE             0x80
#define DWM1000_READ              0x00
#define DWM1000_SUB_INDEX         0x40
#define DWM1000_RW_SUB_EXT        0x80
#define DWM1000_SUB_EXT           0x40

/* DWM1000 SYS_CTRL Register Bit Masks */
#define DWM1000_SYS_CTRL_TXSTRT   0x02
#define DWM1000_SYS_CTRL_TXDLYS   0x04
#define DWM1000_SYS_CTRL_TRXOFF   0x40
#define DWM1000_SYS_CTRL_RXENAB   0x100
#define DWM1000_SYS_CTRL_RXDLYS   0x200

/* DWM1000 SYS_STATUS Register Bit Masks */
#define DWM1000_SYS_STATUS_IRQS   0x01
#define DWM1000_SYS_STATUS_CPLOCK 0x02
#define DWM1000_SYS_STATUS_ESYNCR 0x04
#define DWM1000_SYS_STATUS_AAT    0x08
#define DWM1000_SYS_STATUS_TXFRB  0x10
#define DWM1000_SYS_STATUS_TXPRS  0x20
#define DWM1000_SYS_STATUS_TXPHS  0x40
#define DWM1000_SYS_STATUS_TXFRS  0x80
#define DWM1000_SYS_STATUS_RXPRD  0x100
#define DWM1000_SYS_STATUS_RXSFDD 0x200
#define DWM1000_SYS_STATUS_LDEDONE 0x400
#define DWM1000_SYS_STATUS_RXPHD  0x800
#define DWM1000_SYS_STATUS_RXPHE  0x1000
#define DWM1000_SYS_STATUS_RXDFR  0x2000
#define DWM1000_SYS_STATUS_RXFCG  0x4000
#define DWM1000_SYS_STATUS_RXFCE  0x8000
#define DWM1000_SYS_STATUS_RXRFSL 0x10000
#define DWM1000_SYS_STATUS_RXRFTO 0x20000
#define DWM1000_SYS_STATUS_LDEERR 0x40000

/* Expected device ID */
#define DWM1000_DEVICE_ID         0xDECA0130


extern SPI_HandleTypeDef hspi2;
#define DWM1000_SPI_Handle hspi2

/* Function Prototypes */
uint8_t DWM1000_Init(void);
void DWM1000_CS_Low(void);
void DWM1000_CS_High(void);
uint32_t DWM1000_ReadDeviceID(void);
void DWM1000_WriteReg(uint8_t reg, uint16_t offset, uint8_t *data, uint16_t len);
void DWM1000_ReadReg(uint8_t reg, uint16_t offset, uint8_t *data, uint16_t len);
uint8_t DWM1000_ConfigForTx(void);
uint8_t DWM1000_ConfigForRx(void);
void DWM1000_SendData(uint8_t *data, uint16_t len);
uint16_t DWM1000_ReceiveData(uint8_t *data);


void reset_DW1000(void);
static void SPI_ChangeRate(SPI_TypeDef *SPIx, uint16_t scalingfactor);
void spi_set_rate_low(void);
void spi_set_rate_high(void);
/* Diagnostic Functions */
uint8_t UWB_Hardware_Check(void);
uint8_t TestSPIReadDeviceID(const char* mode_name);

/* Task Prototype */
void UWB_Task(void *argument);

#endif /* __DWM1000_H */ 


