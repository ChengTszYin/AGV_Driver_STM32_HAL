/* host-test stub of Core/Inc/usart.h - only what chassis.cpp touches */
#ifndef FW_STUB_USART_H
#define FW_STUB_USART_H
#include <stdint.h>

typedef struct { int dummy; } UART_HandleTypeDef;
extern UART_HandleTypeDef huart1, huart2, huart3;

#ifndef FW_STUB_HAL_TYPES
#define FW_STUB_HAL_TYPES
typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
#endif
#define HAL_MAX_DELAY 0xFFFFFFFFu

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *p, uint16_t n, uint32_t t);

#define LOG(format, ...)          do { } while (0)
#define LOG_FROM_ISR(format, ...) do { } while (0)
#endif
