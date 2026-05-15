#include "bsp_sd.h"
#include "main.h"
#include "string.h"
#include <stdio.h>


/* SDIO transfer mode */
#define SDIO_TRANS_BLOCK_MD_POLLING (0U)
#define SDIO_TRANS_BLOCK_MD_INT (1U)
#define SDIO_TRANS_BLOCK_MD_DMA (2U)
#define SDIO_TRANS_BLOCK_MD (SDIO_TRANS_BLOCK_MD_DMA)

stc_sd_handle_t Sd2Handle; // SD card handle

stc_sd_handle_t *Sdio2Card_GetHandle(void)
{
    return &Sd2Handle;
}

/* SDIO block numbers */
#define SD_CARD_BLK_SIZE (512U)
#define SD_CARD_BLK_NUM (10U) // 或者是你需要的连读块数
#define SD_CARD_DETECT_TIMEOUT (100UL)

static uint8_t u8WriteBlocks[SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM];
static uint8_t u8ReadBlocks[SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM];

/* SD2 DMA configuration define
 * NOTE: ADC uses DMA2 CH0, so SDIOC2 uses CH2/CH3 to avoid conflict */
#define SD2_DMA_UNIT (CM_DMA2)
#define SD2_DMA_CLK (FCG0_PERIPH_DMA2 | FCG0_PERIPH_AOS)
#define SD2_DMA_TX_CH (DMA_CH2)
#define SD2_DMA_RX_CH (DMA_CH3)
#define SD2_DMA_TX_TRIG_CH (AOS_DMA2_2)
#define SD2_DMA_RX_TRIG_CH (AOS_DMA2_3)
#define SD2_DMA_TX_TRIG_SRC (EVT_SRC_SDIOC2_DMAW)
#define SD2_DMA_RX_TRIG_SRC (EVT_SRC_SDIOC2_DMAR)

/* SD2 configuration define */
#define SD2_UNIT (CM_SDIOC2)
#define SD2_CLK (FCG1_PERIPH_SDIOC2)
#define SD2_INT_SRC (INT_SRC_SDIOC2_SD)
#define SD2_IRQ (INT007_IRQn)
/* CK = PC13 */
#define SD2_CK_PORT (GPIO_PORT_C)
#define SD2_CK_PIN (GPIO_PIN_13)
/* CMD = PB00 */
#define SD2_CMD_PORT (GPIO_PORT_B)
#define SD2_CMD_PIN (GPIO_PIN_00)
/* D0 = PB13 */
#define SD2_D0_PORT (GPIO_PORT_B)
#define SD2_D0_PIN (GPIO_PIN_13)
/* D1 = PB12 */
#define SD2_D1_PORT (GPIO_PORT_B)
#define SD2_D1_PIN (GPIO_PIN_12)
/* D2 = PB02 */
#define SD2_D2_PORT (GPIO_PORT_B)
#define SD2_D2_PIN (GPIO_PIN_02)
/* D3 = PB01 */
#define SD2_D3_PORT (GPIO_PORT_B)
#define SD2_D3_PIN (GPIO_PIN_01)

#if (SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_DMA)
static void SdioCard_DMAInit(void);
#endif

#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
/**
 * @brief  SDIOC2 transfer complete interrupt callback function.
 */
/* Insert detection is handled by test-signal during manual init */
static void Sd2Card_TransCompleteIrqCallback(void)
{
    SD_IRQHandler(&Sd2Handle);
}
#endif

// SD card (via SDIO) configuration
int32_t Sdio2Card_Init(stc_sd_handle_t *pstcHost)
{
    int32_t i32Ret = LL_ERR;

    /* Unlock GPIO to allow register writes */
    GPIO_REG_Unlock();

#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
    stc_irq_signin_config_t stcSdiocIrq;
    stcSdiocIrq.enIntSrc = SD2_INT_SRC; // SDIOC2_SD interrupt source
    stcSdiocIrq.enIRQn = SD2_IRQ;       // IRQ channel (INT006_IRQn)
    stcSdiocIrq.pfnCallback = &Sd2Card_TransCompleteIrqCallback;
    (void)INTC_IrqSignIn(&stcSdiocIrq);
    NVIC_ClearPendingIRQ(stcSdiocIrq.enIRQn);
    NVIC_SetPriority(stcSdiocIrq.enIRQn, DDL_IRQ_PRIO_DEFAULT);
    NVIC_EnableIRQ(stcSdiocIrq.enIRQn);
#endif

    /* --- ULTIMATE UNLOCK SEQUENCE --- */
    /* Unlock PWC (Power Controller) - sometimes blocks other register access */
    PWC_REG_Unlock(PWC_UNLOCK_CODE0 | PWC_UNLOCK_CODE1 | PWC_UNLOCK_CODE2);

    /* Diagnostic: Where does the library think PWPR is? */
    // DDL_Printf("DIAG: PWPR_ADDR=0x%08lX\r\n", (uint32_t)(&CM_GPIO->PWPR));

    /* Unlock GPIO (Library call) */
    GPIO_REG_Unlock();
    /* Hard-code direct write to PWPR using the official macro's address if possible */
    CM_GPIO->PWPR = 0xA503U;

    /* Release JTAG pins (keep SWD only). PB03 is JTAG TDO by default,
       which conflicts with SD2 D0. Without this, D0 data line is unusable. */
    GPIO_SetDebugPort(GPIO_PIN_DEBUG_JTAG, DISABLE);
    GPIO_SetDebugPort(GPIO_PIN_DEBUG_SWD, ENABLE);

    stc_gpio_init_t stcGpioInit;
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDrv = PIN_HIGH_DRV; /* High drive capacity for SDIO */
    stcGpioInit.u16PullUp = PIN_PU_ON;    /* Internal pull-up for SDIO */

    GPIO_Init(SD2_CK_PORT, SD2_CK_PIN, &stcGpioInit);
    GPIO_Init(SD2_CMD_PORT, SD2_CMD_PIN, &stcGpioInit);
    GPIO_Init(SD2_D0_PORT, SD2_D0_PIN, &stcGpioInit);
    GPIO_Init(SD2_D1_PORT, SD2_D1_PIN, &stcGpioInit);
    GPIO_Init(SD2_D2_PORT, SD2_D2_PIN, &stcGpioInit);
    GPIO_Init(SD2_D3_PORT, SD2_D3_PIN, &stcGpioInit);

    /* SD pins configuration */
    GPIO_SetFunc(SD2_CK_PORT, SD2_CK_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_CMD_PORT, SD2_CMD_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_D0_PORT, SD2_D0_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_D1_PORT, SD2_D1_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_D2_PORT, SD2_D2_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_D3_PORT, SD2_D3_PIN, GPIO_FUNC_9);

    /* Set and Verify EACH pin immediately */
    GPIO_SetFunc(SD2_CK_PORT, SD2_CK_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_CMD_PORT, SD2_CMD_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_D0_PORT, SD2_D0_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_D1_PORT, SD2_D1_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_D2_PORT, SD2_D2_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD2_D3_PORT, SD2_D3_PIN, GPIO_FUNC_9);

    /* Immediate runtime verification before relocking */
    {
        uint16_t pc13 = CM_GPIO->PFSRC13;
        uint16_t pb00 = CM_GPIO->PFSRB0;
        uint16_t pb13 = CM_GPIO->PFSRB13;
        uint16_t pb12 = CM_GPIO->PFSRB12;
        uint16_t pwpr = CM_GPIO->PWPR;
/*
        DDL_Printf("DEBUG: PWPR=0x%X, PC13_FUNC=0x%X, PB0_FUNC=0x%X, PB13_FUNC=0x%X, PB12_FUNC=0x%X\r\n", 
                   pwpr, pc13, pb00, pb13, pb12);
*/
    }

    /* Enable SD clock */
    FCG_Fcg1PeriphClockCmd(SD2_CLK, ENABLE);

    GPIO_REG_Lock();
    /* --- END CORE PIN CONFIG --- */

    /* Configure structure initialization */
    pstcHost->SDIOCx = SD2_UNIT;
    pstcHost->stcSdiocInit.u32Mode = SDIOC_MD_SD;
    /* Use test signal for card-detect (treat as inserted) to avoid CD pin mismatch */
    pstcHost->stcSdiocInit.u8CardDetect = SDIOC_CARD_DETECT_TEST_SIGNAL;
    pstcHost->stcSdiocInit.u8SpeedMode = SDIOC_SPEED_MD_HIGH;
    pstcHost->stcSdiocInit.u8BusWidth = SDIOC_BUS_WIDTH_4BIT;
    pstcHost->stcSdiocInit.u16ClockDiv = SDIOC_CLK_DIV2;
#if SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_DMA
    SdioCard_DMAInit();
    pstcHost->DMAx = SD2_DMA_UNIT;
    pstcHost->u8DmaTxCh = SD2_DMA_TX_CH;
    pstcHost->u8DmaRxCh = SD2_DMA_RX_CH;
#else
    pstcHost->DMAx = NULL;
#endif

    if (LL_OK == SDIOC_SWReset(pstcHost->SDIOCx, SDIOC_SW_RST_ALL))
    {
        if (SDIOC_CARD_DETECT_TEST_SIGNAL == pstcHost->stcSdiocInit.u8CardDetect)
        {
            /* Enable test-signal card-detect source (CDSS) BEFORE setting the
               test level, so that SDIOC_GetInsertStatus reads CSS/CIN from the
               test signal rather than the CD pin.  SDIOC_SWReset cleared the
               HOSTCON register, so CDSS must be re-applied here. */
            SET_REG8_BIT(pstcHost->SDIOCx->HOSTCON, SDIOC_HOSTCON_CDSS);
            SDIOC_SetCardDetectTestLevel(pstcHost->SDIOCx, SDIOC_CARD_DETECT_TEST_LVL_LOW);
        }

        /* Runtime verification of Pin Function (PFSR) via direct memory read */
        {
            uint16_t pc13_val = CM_GPIO->PFSRC13;
            uint16_t pb00_val = CM_GPIO->PFSRB0;
            uint16_t pb13_val = CM_GPIO->PFSRB13;
            uint16_t pb12_val = CM_GPIO->PFSRB12;
//            DDL_Printf("Pin Verify: PC13=0x%X, PB0=0x%X, PB13=0x%X, PB12=0x%X\r\n", pc13_val, pb00_val, pb13_val, pb12_val);
        }
        /* Manually force clock for initialization to avoid the 0x8000 calculation bug */
        SDIOC_ClockCmd(pstcHost->SDIOCx, DISABLE);
        SDIOC_SetClockDiv(pstcHost->SDIOCx, SDIOC_CLK_DIV256); // Safe ~390kHz
        SDIOC_ClockCmd(pstcHost->SDIOCx, ENABLE);
        DDL_DelayMS(10U);

        int32_t init_ret;
//        DDL_Printf("SDIO_C2: SD_Init starting... EXCLK=%lu Hz\r\n",
//                   SystemCoreClock / (0x01UL << ((CM_CMU->SCFGR >> 4U) & 0x07U)));
/*
        DDL_Printf("SDIO_C2: ClkDiv=0x%04X SpeedMode=0x%02X BusWidth=0x%02X\r\n",
                   pstcHost->stcSdiocInit.u16ClockDiv,
                   pstcHost->stcSdiocInit.u8SpeedMode,
                   pstcHost->stcSdiocInit.u8BusWidth);
*/

        init_ret = SD_Init(pstcHost);
        if (LL_OK == init_ret)
        {
            i32Ret = LL_OK;
            // DDL_Printf("SDIO_C2: SD_Init OK, CLKCON=0x%04X HOSTCON=0x%02X\r\n",
            //            pstcHost->SDIOCx->CLKCON, pstcHost->SDIOCx->HOSTCON);
        }
        else
        {
            DDL_Printf("SDIO_C2: Initialize failed! err=%d errCode=0x%08lX\r\n",
                       init_ret, pstcHost->u32ErrorCode);
        }
    }
    else
    {
        DDL_Printf("Reset SDIOC failed!\r\n");
    }

    return i32Ret;
}

#if (SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_DMA)
// DMA configuration for SDIO card data transfer
static void SdioCard_DMAInit(void)
{
    stc_dma_init_t stcDmaInit;

    /* Enable DMA and AOS clock */
    FCG_Fcg0PeriphClockCmd(SD2_DMA_CLK, ENABLE);

    (void)DMA_StructInit(&stcDmaInit);
    /* Configure SDIO DMA Transfer */
    stcDmaInit.u32IntEn = DMA_INT_DISABLE;
    stcDmaInit.u32DataWidth = DMA_DATAWIDTH_32BIT;
    stcDmaInit.u32SrcAddrInc = DMA_SRC_ADDR_INC;
    stcDmaInit.u32DestAddrInc = DMA_DEST_ADDR_FIX;
    if (LL_OK != DMA_Init(SD2_DMA_UNIT, SD2_DMA_TX_CH, &stcDmaInit))
    {
        for (;;)
        {
        }
    }
    /* Configure SDIO DMA Receive */
    stcDmaInit.u32SrcAddrInc = DMA_SRC_ADDR_FIX;
    stcDmaInit.u32DestAddrInc = DMA_DEST_ADDR_INC;
    if (LL_OK != DMA_Init(SD2_DMA_UNIT, SD2_DMA_RX_CH, &stcDmaInit))
    {
        for (;;)
        {
        }
    }

    AOS_SetTriggerEventSrc(SD2_DMA_TX_TRIG_CH, SD2_DMA_TX_TRIG_SRC);
    AOS_SetTriggerEventSrc(SD2_DMA_RX_TRIG_CH, SD2_DMA_RX_TRIG_SRC);

    /* Enable DMA */
    DMA_Cmd(SD2_DMA_UNIT, ENABLE);
}
#endif

/**
 * @brief  SD card erase.
 * @param  None
 * @retval int32_t:
 *           - LL_OK: SD card erase success
 *           - LL_ERR: SD card erase error
 */
int32_t Sd2Card_Erase(void)
{
    uint32_t i;
    int32_t i32Ret = LL_OK;

    /* Initialize read/write blocks */
    (void)memset(u8ReadBlocks, 0x20, (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM));
    /* Erase SD card */
    if (LL_OK != SD_Erase(&Sd2Handle, 0UL, SD_CARD_BLK_NUM - 1U))
    {
        i32Ret = LL_ERR;
    }
    if (LL_OK != SD_ReadBlocks(&Sd2Handle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8ReadBlocks, 2000UL))
    {
        i32Ret = LL_ERR;
    }

    /* Check whether data value is OxFF or 0x00 after erase SD card */
    for (i = 0UL; i < (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM); i++)
    {
        if ((0x00U != u8ReadBlocks[i]) && (0xFFU != u8ReadBlocks[i]))
        {
            i32Ret = LL_ERR;
            break;
        }
    }
    if (LL_OK != i32Ret)
    {
        DDL_Printf("SD card erase failed!\r\n");
    }

    return i32Ret;
}

/**
 * @brief  SD card multi-block read/write.
 * @param  None
 * @retval int32_t:
 *           - LL_OK: SD card multi-block read/write success
 *           - LL_ERR: SD card multi-block read/write error
 */
int32_t Sd2Card_RdWrMultiBlock(void)
{
    int32_t i32Ret = LL_OK;

    /* Initialize read/write blocks */
    (void)memset(u8WriteBlocks, 0x20, (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM));
    (void)memset(u8ReadBlocks, 0, (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM));
    /* Write SD card */
    if (LL_OK != SD_WriteBlocks(&Sd2Handle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8WriteBlocks, 2000UL))
    {
        i32Ret = LL_ERR;
    }

    /* Read SD card */
    if (LL_OK != SD_ReadBlocks(&Sd2Handle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8ReadBlocks, 2000UL))
    {
        i32Ret = LL_ERR;
    }

    /* Check data value */
    if (0 != memcmp(u8WriteBlocks, u8ReadBlocks, (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM)))
    {
        i32Ret = LL_ERR;
    }
    if (LL_OK != i32Ret)
    {
        DDL_Printf("SD card multi-block read/write failed!\r\n");
    }

    return i32Ret;
}

/* Functions SdCard_ClearDmaState, SdCard_IsTxComplete, SdCard_HasError removed since State is now managed by m_u8SdState in main.c */

int32_t Sd2Card_WriteBlocksDMA(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data)
{
    int32_t i32Ret = LL_ERR;

#if SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_DMA
    i32Ret = SD_WriteBlocks_DMA(&Sd2Handle, u32BlockAddr, u16BlockCount, pu8Data);
#else
    (void)u32BlockAddr;
    (void)u16BlockCount;
    (void)pu8Data;
#endif

    return i32Ret;
}

int32_t Sd2Card_ReadBlocksDMA(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data)
{
    int32_t i32Ret = LL_ERR;

#if SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_DMA
    i32Ret = SD_ReadBlocks_DMA(&Sd2Handle, u32BlockAddr, u16BlockCount, pu8Data);
#else
    (void)u32BlockAddr;
    (void)u16BlockCount;
    (void)pu8Data;
#endif

    return i32Ret;
}

/**
 * @brief  SD2 polling读取 (用于读取模式)
 */
int32_t Sd2Card_ReadBlocks(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data, uint32_t u32Timeout)
{
    return SD_ReadBlocks(&Sd2Handle, u32BlockAddr, u16BlockCount, pu8Data, u32Timeout);
}

void SD2_Info(void)
{
    stc_sd_card_info_t stcCardInfo;
    char string[128];
    SD_GetCardInfo(&Sd2Handle, &stcCardInfo);
    snprintf(string, sizeof(string), "Card Info: Type=%d, Size=%d MB, BlockSize=%d",
             stcCardInfo.u32CardType, stcCardInfo.u32BlockNum, stcCardInfo.u32BlockSize);
    DDL_Printf("%s\r\n", string);
}
