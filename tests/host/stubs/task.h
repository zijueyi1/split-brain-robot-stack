#pragma once

#include "FreeRTOS.h"

typedef void *TaskHandle_t;

void vTaskNotifyGiveFromISR(TaskHandle_t xTaskToNotify, BaseType_t *pxHigherPriorityTaskWoken);

#define portYIELD_FROM_ISR(xHigherPriorityTaskWoken) ((void)(xHigherPriorityTaskWoken))
