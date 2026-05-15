#ifndef GPIO_H
#define GPIO_H

#include "main.h"

/* SD 测速引脚定义 */
#define SD1_SPEED_GPIO_PORT    GPIO_PORT_D
#define SD1_SPEED_GPIO_PIN     GPIO_PIN_06

#define SD2_SPEED_GPIO_PORT    GPIO_PORT_D
#define SD2_SPEED_GPIO_PIN     GPIO_PIN_05

/* ADC 测速引脚定义 (PB5, 避免与 CH346 数据总线 PC0~PC7 冲突) */
#define ADC_SPEED_GPIO_PORT   GPIO_PORT_B
#define ADC_SPEED_GPIO_PIN    GPIO_PIN_05

/* SD 擦除控制引脚 (PA5) */
#define ERASE_CTL_GPIO_PORT    GPIO_PORT_A
#define ERASE_CTL_GPIO_PIN     GPIO_PIN_05

#define SD1_SPEED_PIN_H()   ((void)0)
#define SD1_SPEED_PIN_L()   ((void)0)
#define SD1_SPEED_PIN_T()   ((void)0)

#define SD2_SPEED_PIN_H()   ((void)0)
#define SD2_SPEED_PIN_L()   ((void)0)
#define SD2_SPEED_PIN_T()   ((void)0)

#define ERASE_CTL_PIN_READ() GPIO_ReadInputPins(ERASE_CTL_GPIO_PORT, ERASE_CTL_GPIO_PIN)

#define LED_GPIO_PORT   GPIO_PORT_E
#define LED_GPIO_PIN    GPIO_PIN_02

#define LED2_GPIO_PORT   GPIO_PORT_E
#define LED2_GPIO_PIN    GPIO_PIN_03

#define LED3_GPIO_PORT   GPIO_PORT_E
#define LED3_GPIO_PIN    GPIO_PIN_04

#define LED_PIN_H()   GPIO_SetPins(LED_GPIO_PORT, LED_GPIO_PIN)
#define LED_PIN_L()   GPIO_ResetPins(LED_GPIO_PORT, LED_GPIO_PIN)
#define LED_PIN_T()   GPIO_TogglePins(LED_GPIO_PORT, LED_GPIO_PIN)

#define LED2_PIN_H()   GPIO_SetPins(LED2_GPIO_PORT, LED2_GPIO_PIN)
#define LED2_PIN_L()   GPIO_ResetPins(LED2_GPIO_PORT, LED2_GPIO_PIN)
#define LED2_PIN_T()   GPIO_TogglePins(LED2_GPIO_PORT, LED2_GPIO_PIN)

#define LED3_PIN_H()   GPIO_SetPins(LED3_GPIO_PORT, LED3_GPIO_PIN)
#define LED3_PIN_L()   GPIO_ResetPins(LED3_GPIO_PORT, LED3_GPIO_PIN)
#define LED3_PIN_T()   GPIO_TogglePins(LED3_GPIO_PORT, LED3_GPIO_PIN)

void gpio_init(void);

#endif /* GPIO_H */



