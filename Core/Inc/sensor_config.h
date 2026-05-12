#pragma once

// SPI1 Pin Definitions
#define SPI1_SCK_PIN     GPIO_PIN_3   // SPI1 SCK on PB3
#define SPI1_SCK_PORT    GPIOB
#define SPI1_MISO_PIN    GPIO_PIN_4   // SPI1 MISO on PB4
#define SPI1_MISO_PORT   GPIOB
#define SPI1_MOSI_PIN    GPIO_PIN_5   // SPI1 MOSI on PB5
#define SPI1_MOSI_PORT   GPIOB

// Chip Select (CS) Pin Definitions
#define LSM9DS1_XG_CS_PIN    GPIO_PIN_6   // LSM9DS1 Accel/Gyro CS on PA6
#define LSM9DS1_XG_CS_PORT   GPIOA
#define LSM9DS1_M_CS_PIN     GPIO_PIN_9   // LSM9DS1 Magnetometer CS on PC9
#define LSM9DS1_M_CS_PORT    GPIOC
#define BMP388_CS_PIN        GPIO_PIN_7   // BMP388 CS on PC7
#define BMP388_CS_PORT       GPIOC

// LSM9DS1 寄存器地址
#define LSM9DS1_WHO_AM_I          0x0F
#define LSM9DS1_CTRL_REG1_G       0x10
#define LSM9DS1_CTRL_REG6_XL      0x20
#define LSM9DS1_CTRL_REG8         0x22
#define LSM9DS1_OUT_X_L_G         0x18
#define LSM9DS1_OUT_X_H_G         0x19
#define LSM9DS1_OUT_Y_L_G         0x1A
#define LSM9DS1_OUT_Y_H_G         0x1B
#define LSM9DS1_OUT_Z_L_G         0x1C
#define LSM9DS1_OUT_Z_H_G         0x1D
#define LSM9DS1_OUT_X_L_XL        0x28
#define LSM9DS1_OUT_X_H_XL        0x29
#define LSM9DS1_OUT_Y_L_XL        0x2A
#define LSM9DS1_OUT_Y_H_XL        0x2B
#define LSM9DS1_OUT_Z_L_XL        0x2C
#define LSM9DS1_OUT_Z_H_XL        0x2D

// LSM9DS1 磁力计寄存器地址

#define LSM9DS1_CTRL_REG1_M       0x20
#define LSM9DS1_CTRL_REG2_M       0x21
#define LSM9DS1_CTRL_REG3_M       0x22
#define LSM9DS1_OUT_X_L_M         0x28
#define LSM9DS1_OUT_X_H_M         0x29
#define LSM9DS1_OUT_Y_L_M         0x2A
#define LSM9DS1_OUT_Y_H_M         0x2B
#define LSM9DS1_OUT_Z_L_M         0x2C
#define LSM9DS1_OUT_Z_H_M         0x2D


// LSM9DS1 寄存器定义
#define LSM9DS1_OUT_X_L_G       0x18
#define LSM9DS1_CTRL_REG6_XL    0x20
#define LSM9DS1_OUT_X_L_XL      0x28
#define LSM9DS1_WHO_AM_I_M      0x0F
#define LSM9DS1_CTRL_REG1_M     0x20
#define LSM9DS1_OUT_X_L_M       0x28

// BMP388 寄存器定义
#define BMP3_REG_CHIP_ID    0x00    // BMP388芯片ID寄存器地址
#define BMP3_REG_CMD        0x7E    // 命令寄存器
#define BMP3_REG_PWR_CTRL   0x1B    // 电源控制寄存器
#define BMP3_REG_OSR        0x1C    // 过采样寄存器
#define BMP3_REG_ODR        0x1D    // 输出数据率寄存器
#define BMP3_REG_CONFIG     0x1F    // 配置寄存器
#define BMP3_REG_STATUS     0x03    // 状态寄存器
#define BMP3_REG_DATA       0x04    // 数据寄存器起始地址
#define BMP3_REG_ERR        0x02    // 错误寄存器
#define BMP388_IF_CONF      0x1A     //接口寄存器

