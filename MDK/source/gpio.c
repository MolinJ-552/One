#include "hc32_ll_gpio.h"
#include "main.h"
#include "gpio.h"

/* 端口/引脚定义已移至 gpio.h，此处不再重复定义 */

void gpio_init(void)
{
    stc_gpio_init_t stcGpioInit;
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinDrv = PIN_HIGH_DRV;
    (void)GPIO_Init(SD1_SPEED_GPIO_PORT, SD1_SPEED_GPIO_PIN, &stcGpioInit);
    (void)GPIO_Init(SD2_SPEED_GPIO_PORT, SD2_SPEED_GPIO_PIN, &stcGpioInit);
    (void)GPIO_Init(ADC_SPEED_GPIO_PORT, ADC_SPEED_GPIO_PIN, &stcGpioInit);
    (void)GPIO_Init(LED_GPIO_PORT, LED_GPIO_PIN, &stcGpioInit);
    (void)GPIO_Init(LED2_GPIO_PORT, LED2_GPIO_PIN, &stcGpioInit);
    (void)GPIO_Init(LED3_GPIO_PORT, LED3_GPIO_PIN, &stcGpioInit);
    
    /* PA5 for Erase Trigger (Input with Pull-up) */
    stcGpioInit.u16PinDir = PIN_DIR_IN;
    stcGpioInit.u16PullUp = PIN_PU_ON;
    (void)GPIO_Init(ERASE_CTL_GPIO_PORT, ERASE_CTL_GPIO_PIN, &stcGpioInit);
}
