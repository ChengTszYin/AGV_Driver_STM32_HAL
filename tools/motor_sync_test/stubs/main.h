/* host-test stub of Core/Inc/main.h */
#ifndef FW_STUB_MAIN_H
#define FW_STUB_MAIN_H
#include <stdint.h>
#include "usart.h"

typedef struct { int dummy; } GPIO_TypeDef;
/* real HAL defines these as ((GPIO_TypeDef *) base_address) pointers */
extern GPIO_TypeDef fw_gpio_a, fw_gpio_b, fw_gpio_c;
#define GPIOA (&fw_gpio_a)
#define GPIOB (&fw_gpio_b)
#define GPIOC (&fw_gpio_c)

#define GPIO_PIN_12 0x1000u
#define GPIO_PIN_13 0x2000u
#define GPIO_PIN_14 0x4000u
#define GPIO_PIN_15 0x8000u

typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
#endif
