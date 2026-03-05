#include "SD.h"
#include "bsp_sd.h"
#include "main.h"
#include "string.h"
#include <stdio.h>

/* SDIO transfer mode */
#define SDIO_TRANS_BLOCK_MD_POLLING (0U)
#define SDIO_TRANS_BLOCK_MD_INT (1U)
#define SDIO_TRANS_BLOCK_MD_DMA (2U)
/* Populate the following macro with an value, reference "SDIO transfer mode" */
#define SDIO_TRANS_BLOCK_MD (SDIO_TRANS_BLOCK_MD_DMA)

stc_sd_handle_t SdHandle; // SD card handle

/* SD DMA configuration define */
#define SD_DMA_UNIT (CM_DMA1)
#define SD_DMA_CLK (FCG0_PERIPH_DMA1 | FCG0_PERIPH_AOS)
#define SD_DMA_TX_CH (DMA_CH0)
#define SD_DMA_RX_CH (DMA_CH1)
#define SD_DMA_TX_TRIG_CH (AOS_DMA1_0)
#define SD_DMA_RX_TRIG_CH (AOS_DMA1_1)
#define SD_DMA_TX_TRIG_SRC (EVT_SRC_SDIOC1_DMAW)
#define SD_DMA_RX_TRIG_SRC (EVT_SRC_SDIOC1_DMAR)

/* SD configuration define */
#define SD_UNIT (CM_SDIOC1)
#define SD_CLK (FCG1_PERIPH_SDIOC1)
#define SD_INT_SRC (INT_SRC_SDIOC1_SD)
#define SD_IRQ (INT006_IRQn)
/* CK = PC12 */
#define SD_CK_PORT (GPIO_PORT_C)
#define SD_CK_PIN (GPIO_PIN_12)
/* CMD = PD02 */
#define SD_CMD_PORT (GPIO_PORT_D)
#define SD_CMD_PIN (GPIO_PIN_02)
/* D0 = PC08 */
#define SD_D0_PORT (GPIO_PORT_C)
#define SD_D0_PIN (GPIO_PIN_08)
/* D1 = PC09 */
#define SD_D1_PORT (GPIO_PORT_C)
#define SD_D1_PIN (GPIO_PIN_09)
/* D2 = PC10 */
#define SD_D2_PORT (GPIO_PORT_C)
#define SD_D2_PIN (GPIO_PIN_10)
/* D3 = PC11 */
#define SD_D3_PORT (GPIO_PORT_C)
#define SD_D3_PIN (GPIO_PIN_11)

/* SDIO block numbers */
#define SD_CARD_BLK_SIZE (512U)
#define SD_CARD_BLK_NUM (10U) // 或者是你需要的连读块数
#define SD_CARD_DETECT_TIMEOUT (100UL)

static uint8_t u8WriteBlocks[SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM];
static uint8_t u8ReadBlocks[SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM];
#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
static __IO uint8_t g_u8TxCompleteFlag = 0U, g_u8RxCompleteFlag = 0U, g_u8TxRxErrorFlag = 0U;
#endif

#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
/**
 * @brief  SDIOC transfer complete interrupt callback function.
 * @param  None
 * @retval None
 */
static void SdCard_TransCompleteIrqCallback(void)
{
    SD_IRQHandler(&SdHandle);
}

/**
 * @brief  SDIOC TX complete callback function.
 * @param  None
 * @retval None
 */
void SD_TxCompleteCallback(stc_sd_handle_t *handle)
{
    g_u8TxCompleteFlag = 1U;
}

/**
 * @brief  SDIOC RX complete callback function.
 * @param  None
 * @retval None
 */
void SD_RxCompleteCallback(stc_sd_handle_t *handle)
{
    g_u8RxCompleteFlag = 1U;
}

/**
 * @brief  SDIOC error callback function.
 * @param  None
 * @retval None
 */
void SD_ErrorCallback(stc_sd_handle_t *handle)
{
    g_u8TxRxErrorFlag = 1U;
}
#endif

static en_flag_status_t SdioCard_GetInsertState(const CM_SDIOC_TypeDef *SDIOCx);
#if (SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_DMA)
static void SdioCard_DMAInit(void);
#endif

static en_flag_status_t SdioCard_GetInsertState(const CM_SDIOC_TypeDef *SDIOCx)
{
    /* Test-signal detect mode: treat as inserted */
    if (0U != READ_REG8_BIT(SDIOCx->HOSTCON, SDIOC_HOSTCON_CDSS))
    {
        return SET;
    }

    uint32_t u32Count;
    en_flag_status_t enRet = SET;

    u32Count = SD_CARD_DETECT_TIMEOUT * (HCLK_VALUE / 20000UL);
    while (SET != SDIOC_GetInsertStatus(SDIOCx))
    {
        if (0UL == u32Count)
        {
            enRet = RESET;
            break;
        }
        u32Count--;
    }

    return enRet;
}

// SD card (via SDIO) configuration
int32_t SdioCard_Init(stc_sd_handle_t *pstcHost)
{
    int32_t i32Ret = LL_ERR;

#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
    stc_irq_signin_config_t stcIrqSignConfig; // SDIO interrupt config

    /* Interrupt configuration */
    stcIrqSignConfig.enIntSrc = SD_INT_SRC; // SDIOC1_SD interrupt source
    stcIrqSignConfig.enIRQn = SD_IRQ;       // IRQ channel (INT006_IRQn)
    stcIrqSignConfig.pfnCallback = &SdCard_TransCompleteIrqCallback;
    (void)INTC_IrqSignIn(&stcIrqSignConfig);
    NVIC_ClearPendingIRQ(stcIrqSignConfig.enIRQn);
    NVIC_SetPriority(stcIrqSignConfig.enIRQn, DDL_IRQ_PRIO_DEFAULT);
    NVIC_EnableIRQ(stcIrqSignConfig.enIRQn);
#endif

    /* SD pins configuration */
    GPIO_SetFunc(SD_CK_PORT, SD_CK_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD_CMD_PORT, SD_CMD_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD_D0_PORT, SD_D0_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD_D1_PORT, SD_D1_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD_D2_PORT, SD_D2_PIN, GPIO_FUNC_9);
    GPIO_SetFunc(SD_D3_PORT, SD_D3_PIN, GPIO_FUNC_9);

    /* Enable SD clock */
    FCG_Fcg1PeriphClockCmd(SD_CLK, ENABLE);

    /* Configure structure initialization */
    pstcHost->SDIOCx = SD_UNIT;
    pstcHost->stcSdiocInit.u32Mode = SDIOC_MD_SD;
    /* Use test signal for card-detect (treat as inserted) to avoid CD pin mismatch */
    pstcHost->stcSdiocInit.u8CardDetect = SDIOC_CARD_DETECT_TEST_SIGNAL;
    pstcHost->stcSdiocInit.u8SpeedMode = SDIOC_SPEED_MD_HIGH;
    pstcHost->stcSdiocInit.u8BusWidth = SDIOC_BUS_WIDTH_4BIT;
    pstcHost->stcSdiocInit.u16ClockDiv = SDIOC_CLK_DIV2;
#if SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_DMA
    SdioCard_DMAInit();
    pstcHost->DMAx = SD_DMA_UNIT;
    pstcHost->u8DmaTxCh = SD_DMA_TX_CH;
    pstcHost->u8DmaRxCh = SD_DMA_RX_CH;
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

        if (SET != SdioCard_GetInsertState(pstcHost->SDIOCx))
        {
            DDL_Printf("No SDIO card insertion!\r\n");
        }
        else if (LL_OK == SD_Init(pstcHost))
        {
            i32Ret = LL_OK;
        }
        else
        {
            DDL_Printf("SDIO card initialize failed!\r\n");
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
    FCG_Fcg0PeriphClockCmd(SD_DMA_CLK, ENABLE);

    (void)DMA_StructInit(&stcDmaInit);
    /* Configure SDIO DMA Transfer */
    stcDmaInit.u32IntEn = DMA_INT_DISABLE;
    stcDmaInit.u32DataWidth = DMA_DATAWIDTH_32BIT;
    stcDmaInit.u32SrcAddrInc = DMA_SRC_ADDR_INC;
    stcDmaInit.u32DestAddrInc = DMA_DEST_ADDR_FIX;
    if (LL_OK != DMA_Init(SD_DMA_UNIT, SD_DMA_TX_CH, &stcDmaInit))
    {
        for (;;)
        {
        }
    }
    /* Configure SDIO DMA Receive */
    stcDmaInit.u32SrcAddrInc = DMA_SRC_ADDR_FIX;
    stcDmaInit.u32DestAddrInc = DMA_DEST_ADDR_INC;
    if (LL_OK != DMA_Init(SD_DMA_UNIT, SD_DMA_RX_CH, &stcDmaInit))
    {
        for (;;)
        {
        }
    }

    AOS_SetTriggerEventSrc(SD_DMA_TX_TRIG_CH, SD_DMA_TX_TRIG_SRC);
    AOS_SetTriggerEventSrc(SD_DMA_RX_TRIG_CH, SD_DMA_RX_TRIG_SRC);

    /* Enable DMA */
    DMA_Cmd(SD_DMA_UNIT, ENABLE);
}
#endif

/**
 * @brief  SD card erase.
 * @param  None
 * @retval int32_t:
 *           - LL_OK: SD card erase success
 *           - LL_ERR: SD card erase error
 */
int32_t SdCard_Erase(void)
{
    uint32_t i;
    int32_t i32Ret = LL_OK;

    /* Initialize read/write blocks */
    (void)memset(u8ReadBlocks, 0x20, (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM));
    /* Erase SD card */
    if (LL_OK != SD_Erase(&SdHandle, 0UL, SD_CARD_BLK_NUM - 1U))
    {
        i32Ret = LL_ERR;
    }
    g_u8RxCompleteFlag = 0U;
    if (LL_OK != SD_ReadBlocks_DMA(&SdHandle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8ReadBlocks))
    {
        i32Ret = LL_ERR;
    }
    /* Wait for transfer completed */
    while ((0U == g_u8RxCompleteFlag) && (0U == g_u8TxRxErrorFlag))
    {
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
#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
    if (0U != g_u8TxRxErrorFlag)
    {
        i32Ret = LL_ERR;
    }
#endif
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
int32_t SdCard_RdWrMultiBlock(void)
{
    int32_t i32Ret = LL_OK;

    /* Initialize read/write blocks */
    (void)memset(u8WriteBlocks, 0x20, (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM));
    (void)memset(u8ReadBlocks, 0, (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM));
    /* Write SD card */
#if SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_POLLING
    if (LL_OK != SD_WriteBlocks(&SdHandle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8WriteBlocks, 2000U))
    {
        i32Ret = LL_ERR;
    }
#elif SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_INT
    g_u8TxCompleteFlag = 0U;
    if (LL_OK != SD_WriteBlocks_INT(&SdHandle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8WriteBlocks))
    {
        i32Ret = LL_ERR;
    }
    /* Wait for transfer completed */
    while ((0U == g_u8TxCompleteFlag) && (0U == g_u8TxRxErrorFlag))
    {
    }
#else
    g_u8TxCompleteFlag = 0U;
    if (LL_OK != SD_WriteBlocks_DMA(&SdHandle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8WriteBlocks))
    {
        i32Ret = LL_ERR;
    }
    /* Wait for transfer completed */
    while ((0U == g_u8TxCompleteFlag) && (0U == g_u8TxRxErrorFlag))
    {
    }
#endif

    /* Read SD card */
#if SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_POLLING
    if (LL_OK != SD_ReadBlocks(&SdHandle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8ReadBlocks, 2000UL))
    {
        i32Ret = LL_ERR;
    }
#elif SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_INT
    g_u8RxCompleteFlag = 0U;
    if (LL_OK != SD_ReadBlocks_INT(&SdHandle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8ReadBlocks))
    {
        i32Ret = LL_ERR;
    }
    /* Wait for transfer completed */
    while ((0U == g_u8RxCompleteFlag) && (0U == g_u8TxRxErrorFlag))
    {
    }
#else
    g_u8RxCompleteFlag = 0U;
    if (LL_OK != SD_ReadBlocks_DMA(&SdHandle, 0UL, SD_CARD_BLK_NUM, (uint8_t *)u8ReadBlocks))
    {
        i32Ret = LL_ERR;
    }
    /* Wait for transfer completed */
    while ((0U == g_u8RxCompleteFlag) && (0U == g_u8TxRxErrorFlag))
    {
    }
#endif

    /* Check data value */
    if (0 != memcmp(u8WriteBlocks, u8ReadBlocks, (SD_CARD_BLK_SIZE * SD_CARD_BLK_NUM)))
    {
        i32Ret = LL_ERR;
    }
#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
    if (0U != g_u8TxRxErrorFlag)
    {
        i32Ret = LL_ERR;
    }
#endif
    if (LL_OK != i32Ret)
    {
        DDL_Printf("SD card multi-block read/write failed!\r\n");
    }

    return i32Ret;
}

stc_sd_handle_t *SdioCard_GetHandle(void)
{
    return &SdHandle;
}

void SdCard_ClearDmaState(void)
{
#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
    g_u8TxCompleteFlag = 0U;
    g_u8RxCompleteFlag = 0U;
    g_u8TxRxErrorFlag = 0U;
#endif
}

en_flag_status_t SdCard_IsTxComplete(void)
{
#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
    return (0U != g_u8TxCompleteFlag) ? SET : RESET;
#else
    return RESET;
#endif
}

en_flag_status_t SdCard_HasError(void)
{
#if SDIO_TRANS_BLOCK_MD != SDIO_TRANS_BLOCK_MD_POLLING
    return (0U != g_u8TxRxErrorFlag) ? SET : RESET;
#else
    return RESET;
#endif
}

int32_t SdCard_WriteBlocksDMA(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data)
{
    int32_t i32Ret = LL_ERR;

#if SDIO_TRANS_BLOCK_MD == SDIO_TRANS_BLOCK_MD_DMA
    g_u8TxCompleteFlag = 0U;
    g_u8TxRxErrorFlag = 0U;
    i32Ret = SD_WriteBlocks_DMA(&SdHandle, u32BlockAddr, u16BlockCount, pu8Data);
#else
    (void)u32BlockAddr;
    (void)u16BlockCount;
    (void)pu8Data;
#endif

    return i32Ret;
}

void SD_Info(void)
{
    stc_sd_card_info_t stcCardInfo;
    char string[128];
    SD_GetCardInfo(&SdHandle, &stcCardInfo);
    snprintf(string, sizeof(string), "Card Info: Type=%d, Size=%d MB, BlockSize=%d",
             stcCardInfo.u32CardType, stcCardInfo.u32BlockNum, stcCardInfo.u32BlockSize);
    DDL_Printf("%s\r\n", string);
}
