/**
 *******************************************************************************
 * @file  main.c
 * @brief Main program.
 @verbatim
   Change Logs:
   Date             Author          Notes
   2026-02-11       CDT             First version
 @endverbatim
 *******************************************************************************
 */

/*******************************************************************************
 * Include files
 ******************************************************************************/
#include "main.h"
#include "SD.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include <string.h>

/*******************************************************************************
 * Local pre-processor symbols/macros ('#define')
 ******************************************************************************/
#define SD_BLOCK_SIZE (512UL)
#define SD_BUFFER_SIZE (10752UL) /* ceil((5118*2+8)/512)*512 = 21 blocks */
#define SD_BLOCK_COUNT_PER_FRAME (SD_BUFFER_SIZE / SD_BLOCK_SIZE)
#define MAX_FRAME_COUNT (236030UL)

#define ADC_DMA_FRAME_WORDS (5118UL)
#define SD_BUF_U32_SIZE (SD_BUFFER_SIZE / 4UL)

#define CCMRAM_BASE_ADDR (0x10000000UL)
#define CCM_PTR_0 ((uint32_t *)CCMRAM_BASE_ADDR)
#define CCM_PTR_1 ((uint32_t *)(CCMRAM_BASE_ADDR + SD_BUFFER_SIZE))

/*******************************************************************************
 * Local variable definitions ('static')
 ******************************************************************************/
static uint16_t m_au16AdcDmaBuf[2][ADC_DMA_FRAME_WORDS] __attribute__((aligned(4)));
static uint32_t m_au32SdBuf0[SD_BUF_U32_SIZE] __attribute__((aligned(4)));
static uint32_t m_au32SdBuf1[SD_BUF_U32_SIZE] __attribute__((aligned(4)));
static uint32_t *m_apu32SdPool[2] = {m_au32SdBuf0, m_au32SdBuf1};

static volatile uint8_t m_u8CcmFullCount = 0U; /* CCM缓冲区已填充的个数 (0~2) */
static volatile uint8_t m_u8CcmWriteIdx = 0U;  /* CCM缓冲区写入索引 (乒乓切换 0/1) */
static volatile uint8_t m_u8CcmReadIdx = 0U;   /* CCM缓冲区读出索引 (乒乓切换 0/1) */

static volatile uint8_t m_u8WriteIdx = 0U;  /* SD缓冲池写入索引 (乒乓切换 0/1) */
static volatile uint8_t m_u8ReadIdx = 0U;   /* SD缓冲池读出索引 (乒乓切换 0/1) */
static volatile uint8_t m_u8BusyCount = 0U; /* SD缓冲池中待写入SD卡的帧数 (0~2) */

static volatile uint8_t m_u8SdIsBusy = 0U;     /* SD卡DMA写入忙标志 */
static volatile uint8_t m_u8AdcDataReady = 0U; /* ADC DMA采集完成标志 */
static volatile uint8_t m_u8AdcFillIdx = 0U;   /* ADC DMA当前填充的缓冲区索引 (0/1) */
static volatile uint8_t m_u8AdcReadyIdx = 0U;  /* ADC DMA已就绪可读的缓冲区索引 (0/1) */

static volatile uint32_t m_u32FrameCounter = 0UL;     /* 已成功写入SD卡的总帧数 */
static volatile uint32_t m_u32DroppedFrames = 0UL;    /* 丢弃的帧数（缓冲区满时） */
static volatile uint32_t m_u32SuccessfulFrames = 0UL; /* SD卡DMA写入成功的帧数 */
static volatile uint32_t m_u32NextWriteBlock = 1UL;   /* SD卡下一次写入的起始块地址 */
static uint32_t m_u32LastPrintFrame = 0UL;            /* 上次打印状态时的帧号（防重复打印） */

/*******************************************************************************
 * Local function prototypes ('static')
 ******************************************************************************/
static void App_ClkCfg(void);
static void App_PortCfg(void);
static void Process_SD_Data(void);
static void Start_Next_SD_Write(void);
static void Poll_AdcDma(void);
static void Poll_SdDma(void);
static void Pack_AdcFrame_To_SdBuf(const uint16_t *pu16Src, uint32_t *pu32Dst, uint32_t u32FrameNo);
void system_stop(void);

/*******************************************************************************
 * Function implementation - global ('extern') and local ('static')
 ******************************************************************************/
static void App_ClkCfg(void)
{
    stc_clock_xtal_init_t stcXtalInit;
    stc_clock_pll_init_t stcMPLLInit;

    /* Enable XTAL pins analog function (PH0/PH1) */
    GPIO_AnalogCmd(GPIO_PORT_H, (GPIO_PIN_00 | GPIO_PIN_01), ENABLE);

    CLK_SetClockDiv(CLK_BUS_CLK_ALL, (CLK_HCLK_DIV1 | CLK_EXCLK_DIV2 | CLK_PCLK0_DIV1 | CLK_PCLK1_DIV2 |
                                      CLK_PCLK2_DIV4 | CLK_PCLK3_DIV4 | CLK_PCLK4_DIV2));

    SRAM_SetWaitCycle(SRAM_SRAM_ALL, SRAM_WAIT_CYCLE1, SRAM_WAIT_CYCLE1);
    SRAM_SetWaitCycle(SRAM_SRAMH, SRAM_WAIT_CYCLE0, SRAM_WAIT_CYCLE0);
    EFM_SetWaitCycle(EFM_WAIT_CYCLE5);

    (void)CLK_XtalStructInit(&stcXtalInit);
    stcXtalInit.u8State = CLK_XTAL_ON;
    stcXtalInit.u8Drv = CLK_XTAL_DRV_HIGH;
    stcXtalInit.u8Mode = CLK_XTAL_MD_OSC;
    stcXtalInit.u8StableTime = CLK_XTAL_STB_2MS;
    (void)CLK_XtalInit(&stcXtalInit);
    while (SET != CLK_GetStableStatus(CLK_STB_FLAG_XTAL))
    {
    }

    (void)CLK_PLLStructInit(&stcMPLLInit);
    stcMPLLInit.PLLCFGR = 0UL;
    stcMPLLInit.PLLCFGR_f.PLLM = (3UL - 1UL);
    stcMPLLInit.PLLCFGR_f.PLLN = (50UL - 1UL);
    stcMPLLInit.PLLCFGR_f.PLLP = (2UL - 1UL);
    stcMPLLInit.PLLCFGR_f.PLLQ = (2UL - 1UL);
    stcMPLLInit.PLLCFGR_f.PLLR = (2UL - 1UL);
    stcMPLLInit.u8PLLState = CLK_PLL_ON;
    stcMPLLInit.PLLCFGR_f.PLLSRC = CLK_PLL_SRC_XTAL;
    (void)CLK_PLLInit(&stcMPLLInit);
    while (SET != CLK_GetStableStatus(CLK_STB_FLAG_PLL))
    {
    }

    GPIO_SetReadWaitCycle(GPIO_RD_WAIT3);
    PWC_HighSpeedToHighPerformance();
    CLK_SetSysClockSrc(CLK_SYSCLK_SRC_PLL);
    SystemCoreClockUpdate();
}

static void App_PortCfg(void)
{
}

/*ADC buffer pack*/
static void Pack_AdcFrame_To_SdBuf(const uint16_t *pu16Src, uint32_t *pu32Dst, uint32_t u32FrameNo)
{
    uint32_t *pu32Tail;

    memcpy(pu32Dst, pu16Src, ADC_DMA_FRAME_WORDS * 2UL);

    pu32Tail = (uint32_t *)((uint8_t *)pu32Dst + ADC_DMA_FRAME_WORDS * 2UL);
    pu32Tail[0] = u32FrameNo;
    pu32Tail[1] = 0x0D0A0000UL;
}

static void Process_SD_Data(void)
{
    uint32_t *pu32ActiveSdBuf;
    const uint16_t *pu16AdcSrc;

    m_u8AdcDataReady = 0U;
    pu16AdcSrc = m_au16AdcDmaBuf[m_u8AdcReadyIdx];

    if (m_u8BusyCount >= 2U)
    {
        if (m_u8CcmFullCount < 2U)
        {
            uint32_t *pu32CcmDst = (m_u8CcmWriteIdx == 0U) ? CCM_PTR_0 : CCM_PTR_1;
            Pack_AdcFrame_To_SdBuf(pu16AdcSrc, pu32CcmDst, m_u32FrameCounter);
            m_u8CcmWriteIdx = (uint8_t)((m_u8CcmWriteIdx + 1U) % 2U);
            m_u8CcmFullCount++;
        }
        else
        {
            m_u32DroppedFrames++;
        }
        return;
    }

    pu32ActiveSdBuf = m_apu32SdPool[m_u8WriteIdx];
    Pack_AdcFrame_To_SdBuf(pu16AdcSrc, pu32ActiveSdBuf, m_u32FrameCounter);

    __disable_irq();
    m_u8WriteIdx = (uint8_t)((m_u8WriteIdx + 1U) % 2U);
    m_u8BusyCount++;
    __enable_irq();

    if (0U == m_u8SdIsBusy)
    {
        Start_Next_SD_Write();
    }
}

static void Start_Next_SD_Write(void)
{
    uint8_t u8LocalReadIdx;
    uint32_t u32BlockAddr;

    if ((0U == m_u8BusyCount) || (0U != m_u8SdIsBusy))
    {
        return;
    }

    __disable_irq();
    u8LocalReadIdx = m_u8ReadIdx;
    u32BlockAddr = m_u32NextWriteBlock;
    __enable_irq();

    m_u8SdIsBusy = 1U;
    if (LL_OK == SdCard_WriteBlocksDMA(u32BlockAddr, (uint16_t)SD_BLOCK_COUNT_PER_FRAME,
                                       (uint8_t *)m_apu32SdPool[u8LocalReadIdx]))
    {
        m_u32NextWriteBlock += SD_BLOCK_COUNT_PER_FRAME;
    }
    else
    {
        m_u8SdIsBusy = 0U;
        m_u32DroppedFrames++;
    }
}

static void Poll_AdcDma(void)
{
    if (SET == ADC_DMA_IsTransferComplete())
    {
        ADC_DMA_ClearTransferCompleteFlag();

        m_u8AdcReadyIdx = m_u8AdcFillIdx;
        m_u8AdcDataReady = 1U;
        DDL_Printf("m_u8AdcDataReady\n");

        m_u8AdcFillIdx = (uint8_t)((m_u8AdcFillIdx + 1U) % 2U);
        (void)ADC_DMA_Start(m_au16AdcDmaBuf[m_u8AdcFillIdx], (uint16_t)ADC_DMA_FRAME_WORDS);
    }
}

static void Poll_SdDma(void)
{
    if (0U == m_u8SdIsBusy)
    {
        return;
    }

    if (SET == SdCard_HasError())
    {
        SdCard_ClearDmaState();
        m_u8SdIsBusy = 0U;
        m_u32DroppedFrames++;
        return;
    }

    if (SET == SdCard_IsTxComplete())
    {
        SdCard_ClearDmaState();
        m_u8SdIsBusy = 0U;
        m_u32SuccessfulFrames++;

        __disable_irq();
        m_u8ReadIdx = (uint8_t)((m_u8ReadIdx + 1U) % 2U);
        if (m_u8BusyCount > 0U)
        {
            m_u8BusyCount--;
        }
        m_u32FrameCounter++;
        __enable_irq();
    }
}

void system_stop(void)
{
    TMR4_Stop(CM_TMR4_1);
    ADC_Stop(CM_ADC1);
    (void)DMA_ChCmd(CM_DMA2, DMA_CH0, DISABLE);
    DDL_Printf("System stopped\r\n");
    for (;;)
    {
    }
}

int32_t main(void)
{
    stc_sd_handle_t *pstcSdHandle;

    LL_PERIPH_WE(LL_PERIPH_ALL);
    App_ClkCfg();
    App_PortCfg();

    USART_Init();
    TIM_Config();
    ADC_Config();
    ADC_DMA_Config();

    pstcSdHandle = SdioCard_GetHandle();
    if (LL_OK != SdioCard_Init(pstcSdHandle))
    {
        DDL_Printf("SD init failed\r\n");
        system_stop();
    }

    SdCard_ClearDmaState();

    if (LL_OK != ADC_DMA_Start(m_au16AdcDmaBuf[m_u8AdcFillIdx], (uint16_t)ADC_DMA_FRAME_WORDS))
    {
        DDL_Printf("ADC DMA start failed\r\n");
        system_stop();
    }

    if (LL_OK != ADC_StartConversion())
    {
        DDL_Printf("ADC start failed\r\n");
        system_stop();
    }

    LL_PERIPH_WP(LL_PERIPH_ALL);
    DDL_Printf("SD starts recording (HC32 mode)\r\n");

    for (;;)
    {
        Poll_AdcDma();

        if (0U != m_u8AdcDataReady)
        {
            Process_SD_Data();
        }

        if ((m_u8CcmFullCount > 0U) && (m_u8BusyCount < 2U) && (0U == m_u8SdIsBusy))
        {
            uint32_t *pu32Src = (m_u8CcmReadIdx == 0U) ? CCM_PTR_0 : CCM_PTR_1;
            uint32_t *pu32Dst = m_apu32SdPool[m_u8WriteIdx];

            memcpy(pu32Dst, pu32Src, SD_BUFFER_SIZE);

            __disable_irq();
            m_u8WriteIdx = (uint8_t)((m_u8WriteIdx + 1U) % 2U);
            m_u8BusyCount++;
            m_u8CcmReadIdx = (uint8_t)((m_u8CcmReadIdx + 1U) % 2U);
            m_u8CcmFullCount--;
            __enable_irq();

            Start_Next_SD_Write();
        }

        Poll_SdDma();

        if ((0U == m_u8SdIsBusy) && (m_u8BusyCount > 0U))
        {
            Start_Next_SD_Write();
        }

        if ((m_u32FrameCounter > 0UL) && ((m_u32FrameCounter % 50UL) == 0UL) &&
            (m_u32FrameCounter != m_u32LastPrintFrame))
        {
            DDL_Printf("F:%lu S:%lu D:%lu Q:%u CCM:%u\r\n",
                       m_u32FrameCounter, m_u32SuccessfulFrames, m_u32DroppedFrames,
                       m_u8BusyCount, m_u8CcmFullCount);
            m_u32LastPrintFrame = m_u32FrameCounter;
        }

        if (m_u32FrameCounter >= MAX_FRAME_COUNT)
        {
            DDL_Printf("All finished. Drops:%lu\r\n", m_u32DroppedFrames);
            system_stop();
        }
    }
}

/*******************************************************************************
 * EOF
 ******************************************************************************/
