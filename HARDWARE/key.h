#ifndef CAR_KEY_H
#define CAR_KEY_H

#include "stm32f4xx_hal.h"

#define key1 (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_9)  == GPIO_PIN_RESET)
#define key2 (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_10) == GPIO_PIN_RESET)
#define key3 (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_11) == GPIO_PIN_RESET)

/* GPIO 初始化后，在主循环中反复调用。 */
void Key_Poll(void);

#endif
