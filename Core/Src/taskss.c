#include "taskss.h"
#include "sensor.h"
#include "usart.h"
#include "string.h"
#include "stdio.h"

QueueHandle_t SensorDataQueue;
TaskHandle_t SensorTaskHandle;
TaskHandle_t UARTSendTaskHandle;
TaskHandle_t UARTReceiveTaskHandle;

extern UART_HandleTypeDef huart3;

static uint8_t send_data = 1;
static uint8_t rx_buffer[10];
static uint8_t rx_index = 0;
static uint8_t rx_data;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART3) {
        rx_buffer[rx_index] = rx_data;
        char debug[32];
        snprintf(debug, sizeof(debug), "Received: %c (0x%02X), Index: %d\r\n", rx_data, rx_data, rx_index);
        HAL_UART_Transmit(&huart3, (uint8_t *)debug, strlen(debug), 1000);

        if (rx_buffer[rx_index] == '\n') {
            if (strncmp((char *)rx_buffer, "START\n", 6) == 0) {
                send_data = 1;
                HAL_UART_Transmit(&huart3, (uint8_t *)"START received\r\n", 16, 1000);
            } else if (strncmp((char *)rx_buffer, "STOP\n", 5) == 0) {
                send_data = 0;
                HAL_UART_Transmit(&huart3, (uint8_t *)"STOP received\r\n", 15, 1000);
            }
            rx_index = 0;
        } else {
            rx_index++;
            if (rx_index >= sizeof(rx_buffer)) {
                rx_index = 0;
            }
        }
        HAL_UART_Receive_IT(&huart3, &rx_data, 1);
    }
}

void SensorReadTask(void *pvParameters) {
    float accel[3], gyro[3], mag[3], pressure, temp;
    float sensor_data[5];

    HAL_UART_Transmit(&huart3, (uint8_t *)"SensorReadTask running\r\n", 23, 1000);

    while (1) {
        LSM9DS1_ReadData(accel, gyro, mag);
        BMP388_ReadData(&pressure, &temp);

        sensor_data[0] = accel[0];
        sensor_data[1] = gyro[0];
        sensor_data[2] = mag[0];
        sensor_data[3] = pressure;
        sensor_data[4] = temp;

        xQueueSend(SensorDataQueue, sensor_data, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void UARTSendTask(void *pvParameters) {
    float sensor_data[5];
    char buffer[128];

    while (1) {
        if (send_data && xQueueReceive(SensorDataQueue, sensor_data, portMAX_DELAY) == pdPASS) {
            snprintf(buffer, sizeof(buffer),
                     "Accel_X: %.2f g, Gyro_X: %.2f dps, Mag_X: %.2f gauss, Pressure: %.2f hPa, Temp: %.2f C\r\n",
                     (double)sensor_data[0], (double)sensor_data[1], (double)sensor_data[2], (double)sensor_data[3], (double)sensor_data[4]);
            HAL_UART_Transmit(&huart3, (uint8_t *)buffer, strlen(buffer), 1000);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void UARTReceiveTask(void *pvParameters) {
    HAL_UART_Receive_IT(&huart3, &rx_data, 1);
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}


