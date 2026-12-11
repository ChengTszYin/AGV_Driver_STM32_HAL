/* host-test stub of task.h: the scheduler is replaced by a simulated clock */
#ifndef FW_STUB_TASK_H
#define FW_STUB_TASK_H
#include "FreeRTOS.h"

void      vTaskDelay(TickType_t ticks);
void      vTaskDelayUntil(TickType_t *prev, const TickType_t inc);
TickType_t xTaskGetTickCount(void);
void      taskENTER_CRITICAL(void);
void      taskEXIT_CRITICAL(void);
#endif
