#ifndef __TASKSS_H
#define __TASKSS_H

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

extern QueueHandle_t SensorDataQueue;
extern TaskHandle_t SensorTaskHandle;
extern TaskHandle_t UARTSendTaskHandle;
extern TaskHandle_t UARTReceiveTaskHandle;

void SensorReadTask(void *pvParameters);
void UARTSendTask(void *pvParameters);
void UARTReceiveTask(void *pvParameters);

#endif /* __TASKSS_H */




