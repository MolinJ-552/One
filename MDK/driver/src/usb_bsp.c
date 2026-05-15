/**
 *******************************************************************************
 * @file  usb_bsp.c
 * @brief USB BSP configuration.
 *******************************************************************************
 */

/*******************************************************************************
 * Include files
 ******************************************************************************/
#include "usb_bsp.h"
#include "hc32_ll_utility.h"
#include "hc32_ll_gpio.h"
#include "hc32_ll_interrupts.h"
#include "hc32_ll_fcg.h"
#include "hc32_ll_pwc.h"

/*******************************************************************************
 * Function implementation
 ******************************************************************************/

/**
 * @brief  USB BSP initialize - configure GPIO, clocks, etc.
 * @param  [in] pdev                USB device instance
 * @param  [in] pstcPortIdentify    USB port identify
 * @retval None
 */
void usb_bsp_init(usb_core_instance *pdev, stc_usb_port_identify *pstcPortIdentify)
{
    (void)pdev;

    stc_gpio_init_t stcGpioCfg;

    /* USB clock source configuration: use MPLL-P (48MHz) */
    CLK_SetUSBClockSrc(CLK_USBCLK_PLLP);

    /* USB GPIO configuration */
    (void)GPIO_StructInit(&stcGpioCfg);
    stcGpioCfg.u16PinAttr = PIN_ATTR_ANALOG;

    /* DP: PA12, DM: PA11 */
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_11, &stcGpioCfg);
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_12, &stcGpioCfg);

    /* VBUS: PA09 */
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_09, &stcGpioCfg);

    /* Enable USB FS clock */
    FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_USBFS, ENABLE);

    /* USB core ID select */
    pstcPortIdentify->u8CoreID = USBFS_CORE_ID;
}

/**
 * @brief  Microsecond delay.
 * @param  [in] usec    Delay in microseconds.
 * @retval None
 */
void usb_udelay(const uint32_t usec)
{
    DDL_DelayUS(usec);
}

/**
 * @brief  Millisecond delay.
 * @param  [in] msec    Delay in milliseconds.
 * @retval None
 */
void usb_mdelay(const uint32_t msec)
{
    DDL_DelayMS(msec);
}

/**
 * @brief  Configure USB NVIC interrupt.
 * @param  [in] pdev    USB device instance
 * @retval None
 */
void usb_bsp_nvicconfig(usb_core_instance *pdev)
{
    (void)pdev;

    stc_irq_signin_config_t stcIrqSignCfg;

    stcIrqSignCfg.enIRQn      = INT030_IRQn;
    stcIrqSignCfg.enIntSrc    = INT_SRC_USBFS_GLB;
    stcIrqSignCfg.pfnCallback = NULL;
    (void)INTC_IrqSignIn(&stcIrqSignCfg);

    NVIC_ClearPendingIRQ(INT030_IRQn);
    NVIC_SetPriority(INT030_IRQn, DDL_IRQ_PRIO_15);
    NVIC_EnableIRQ(INT030_IRQn);
}

#ifdef USE_HOST_MODE
/**
 * @brief  Configure VBUS for USB Host.
 * @param  [in] pdev    USB device instance
 * @retval None
 */
void usb_bsp_cfgvbus(usb_core_instance *pdev)
{
    (void)pdev;
    /* Configure VBUS drive GPIO if needed for your board */
}

/**
 * @brief  Drive VBUS for USB Host.
 * @param  [in] pdev    USB device instance
 * @param  [in] state   VBUS state (0: off, 1: on)
 * @retval None
 */
void usb_bsp_drivevbus(usb_core_instance *pdev, uint8_t state)
{
    (void)pdev;
    (void)state;
    /* Drive VBUS on/off via GPIO if needed for your board */
}
#endif /* USE_HOST_MODE */

/******************************************************************************
 * EOF (not truncated)
 *****************************************************************************/
