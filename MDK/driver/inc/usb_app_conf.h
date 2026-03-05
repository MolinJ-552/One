/**
 *******************************************************************************
 * @file  usb/usb_host_msc/source/usb_app_conf.h
 * @brief low level driver configuration
 @verbatim
   Change Logs:
   Date             Author          Notes
   2022-03-31       CDT             First version
 @endverbatim
 *******************************************************************************
 * Copyright (C) 2022-2025, Xiaohua Semiconductor Co., Ltd. All rights reserved.
 *
 * This software component is licensed by XHSC under BSD 3-Clause license
 * (the "License"); You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                    opensource.org/licenses/BSD-3-Clause
 *
 *******************************************************************************
 */
#ifndef __USB_APP_CONF_H__
#define __USB_APP_CONF_H__

/* C binding of definitions if building with C++ compiler */
#ifdef __cplusplus
extern "C"
{
#endif

/*******************************************************************************
 * Include files
 ******************************************************************************/

/* USB MODE CONFIGURATION */
#define USB_FS_MODE
#define USE_HOST_MODE
#define USE_DEVICE_MODE

#ifndef USB_FS_MODE
#define USB_FS_MODE
#endif

#ifndef USE_DEVICE_MODE
#ifndef USE_HOST_MODE
#error  "USE_DEVICE_MODE or USE_HOST_MODE should be defined"
#endif
#endif

/* USB DEVICE CONFIGURATION */
#define DEV_MAX_CFG_NUM                          (1U)
#define USBD_ITF_MAX_NUM                         (2U)

/* USB FIFO CONFIGURATION */
#define RX_FIFO_FS_SIZE                          (128U)
#define TXH_NP_FS_FIFOSIZ                        (64U)
#define TXH_P_FS_FIFOSIZ                         (128U)

/* Device TX FIFO sizes (total RX+TX0~TX5 <= 320 words) */
#define TX0_FIFO_FS_SIZE                         (32U)
#define TX1_FIFO_FS_SIZE                         (32U)
#define TX2_FIFO_FS_SIZE                         (32U)
#define TX3_FIFO_FS_SIZE                         (32U)
#define TX4_FIFO_FS_SIZE                         (32U)
#define TX5_FIFO_FS_SIZE                         (32U)

#if ((RX_FIFO_FS_SIZE + TXH_NP_FS_FIFOSIZ + TXH_P_FS_FIFOSIZ) > 320U)
#error  "The USB max FIFO size is 320 x 4 Bytes!"
#endif

/* FUNCTION CONFIGURATION */
#define USBH_MAX_NUM_INTERFACES                  (3U)
#define USBH_MAX_NUM_ENDPOINTS                   (2U)

/* CONFIGURATION FOR MSC */
#define USBH_MSC_MPS_SIZE                        (0x40U)
//#define USB_MSC_FAT_VALID

#ifdef __cplusplus
}
#endif

#endif /* __USB_APP_CONF_H__ */

/*******************************************************************************
 * EOF (not truncated)
 ******************************************************************************/
