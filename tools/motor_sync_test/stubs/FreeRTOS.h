/* host-test stub of FreeRTOS.h (the real one needs portmacro.h + Cortex-M asm) */
#ifndef FW_STUB_FREERTOS_H
#define FW_STUB_FREERTOS_H
#include <stdint.h>
typedef uint32_t TickType_t;
typedef long     BaseType_t;
typedef unsigned long UBaseType_t;

#define pdTRUE       1
#define pdFALSE      0
#define portMAX_DELAY 0xFFFFFFFFu
/* configTICK_RATE_HZ is 1000 in the firmware, so one tick is one millisecond */
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#endif
