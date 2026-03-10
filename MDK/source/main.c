/**
 *******************************************************************************
 * @file  main.c
 * @brief Main program.
 @verbatim
   Change Logs:
   Date             Author          Notes
   2026-02-11       CDT             First version
   2026-03-05       CDT             Zero-copy ping-pong buffer optimization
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
#define RATE_PRINT_INTERVAL_MS (1000UL)

#define ADC_DMA_FRAME_WORDS (5118UL)

/* ---- 4-buffer zero-copy ping-pong scheme ----
 * Buffer[0] <-- ADC DMA filling
 * Buffer[1] <-- stamping frame number, queued for SD
 * Buffer[2] <-- SD DMA writing to card
 * Buffer[3] <-- spare (allows ADC to keep sampling without drops)
 */
#define FRAME_BUF_COUNT (4U)

/*******************************************************************************
 * Local variable definitions ('static')
 ******************************************************************************/
/* 4 unified frame buffers – ADC DMA writes directly here, SD DMA reads from here */
static uint8_t m_au8FrameBuf[FRAME_BUF_COUNT][SD_BUFFER_SIZE] __attribute__((aligned(4)));

/* Ring-buffer indices into m_au8FrameBuf[] */
static volatile uint8_t m_u8AdcFillIdx = 0U; /* ADC DMA is currently filling this buffer  */
static volatile uint8_t m_u8QueueHead = 0U;  /* next buffer for SD DMA to write            */
static volatile uint8_t m_u8QueueCount = 0U; /* how many buffers are filled & waiting for SD */

static volatile uint8_t m_u8SdIsBusy = 0U;     /* SD card DMA write in progress */
static volatile uint8_t m_u8AdcDataReady = 0U; /* ADC DMA transfer complete flag */

static volatile uint32_t m_u32FrameCounter = 0UL;     /* total frames written to SD         */
static volatile uint32_t m_u32DroppedFrames = 0UL;    /* frames dropped (all buffers full)   */
static volatile uint32_t m_u32SuccessfulFrames = 0UL; /* SD DMA write successes              */
static volatile uint32_t m_u32NextWriteBlock = 1UL;   /* next SD block address               */
static uint32_t m_u32LastPrintFrame = 0UL;            /* last frame number for status print  */
static uint32_t m_u32LastRateTick = 0UL;
static uint32_t m_u32LastRateFrame = 0UL;

/*******************************************************************************
 * Local function prototypes ('static')
 ******************************************************************************/
static void App_ClkCfg(void);
static void App_PortCfg(void);
static void Process_SD_Data(void);
static void Start_Next_SD_Write(void);
static void Poll_AdcDma(void);
static void Poll_SdDma(void);
static void Stamp_FrameTail(uint8_t *pu8Buf, uint32_t u32FrameNo);
static void Print_SdRate(void);
void system_stop(void);

void SysTick_Handler(void)
{
    SysTick_IncTick();
}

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

/**
 * @brief  Stamp frame number and end-marker at the tail of a frame buffer
 *         (right after the ADC data region).  No memcpy needed – data is
 *         already in place from ADC DMA.
 * @param  pu8Buf     Pointer to the frame buffer (SD_BUFFER_SIZE bytes)
 * @param  u32FrameNo Frame sequence number
 */
static void Stamp_FrameTail(uint8_t *pu8Buf, uint32_t u32FrameNo)
{
    uint32_t *pu32Tail;

    /* ADC data occupies the first ADC_DMA_FRAME_WORDS * 2 bytes */
    pu32Tail = (uint32_t *)(pu8Buf + ADC_DMA_FRAME_WORDS * 2UL);
    pu32Tail[0] = u32FrameNo;
    pu32Tail[1] = 0x0D0A0000UL;
}

/**
 * @brief  Called when ADC DMA has finished filling a buffer.
 *         Stamps the frame tail in-place and enqueues the buffer for SD write.
 */
static void Process_SD_Data(void)
{
    uint8_t u8DoneIdx;

    m_u8AdcDataReady = 0U;

    /* The buffer that just finished filling is the one BEFORE the current fill index
       (since Poll_AdcDma already advanced m_u8AdcFillIdx). We compute it: */
    u8DoneIdx = (uint8_t)((m_u8AdcFillIdx + FRAME_BUF_COUNT - 1U) % FRAME_BUF_COUNT);

    /* Stamp frame number & end marker directly in the buffer (zero-copy!) */
    Stamp_FrameTail(m_au8FrameBuf[u8DoneIdx], m_u32FrameCounter);

    /* Enqueue this buffer for SD write */
    __disable_irq();
    m_u8QueueCount++;
    __enable_irq();

    /* Kick SD write if idle */
    if (0U == m_u8SdIsBusy)
    {
        Start_Next_SD_Write();
    }
}

/**
 * @brief  Start writing the next queued frame buffer to SD card via DMA.
 */
static void Start_Next_SD_Write(void)
{
    uint8_t u8Idx;
    uint32_t u32BlockAddr;

    if ((0U == m_u8QueueCount) || (0U != m_u8SdIsBusy))
    {
        return;
    }

    __disable_irq();
    u8Idx = m_u8QueueHead;
    u32BlockAddr = m_u32NextWriteBlock;
    __enable_irq();

    m_u8SdIsBusy = 1U;
    if (LL_OK == SdCard_WriteBlocksDMA(u32BlockAddr, (uint16_t)SD_BLOCK_COUNT_PER_FRAME,
                                       m_au8FrameBuf[u8Idx]))
    {
        m_u32NextWriteBlock += SD_BLOCK_COUNT_PER_FRAME;
    }
    else
    {
        m_u8SdIsBusy = 0U;
        m_u32DroppedFrames++;
    }
}

/**
 * @brief  Poll ADC DMA transfer-complete flag.
 *         On completion, advance the fill index to the next free buffer and
 *         re-arm ADC DMA to fill it directly (zero-copy).
 */
static void Poll_AdcDma(void)
{
    uint8_t u8NextIdx;

    if (SET == ADC_DMA_IsTransferComplete())
    {
        ADC_DMA_ClearTransferCompleteFlag();

        /* Compute next fill index */
        u8NextIdx = (uint8_t)((m_u8AdcFillIdx + 1U) % FRAME_BUF_COUNT);

        /* Check if next buffer is free (not queued for SD or being written) */
        if (m_u8QueueCount >= (FRAME_BUF_COUNT - 1U))
        {
            /* All other buffers are occupied – we must drop this upcoming frame.
               Re-arm DMA to the SAME buffer (overwrite it) so hardware doesn't stall. */
            m_u32DroppedFrames++;
            (void)ADC_DMA_Start((uint16_t *)m_au8FrameBuf[m_u8AdcFillIdx],
                                (uint16_t)ADC_DMA_FRAME_WORDS);
            return; /* Don't set AdcDataReady since we're reusing the buffer */
        }

        /* Mark data ready for processing */
        m_u8AdcDataReady = 1U;

        /* Advance fill index and start ADC DMA into the next buffer */
        m_u8AdcFillIdx = u8NextIdx;
        (void)ADC_DMA_Start((uint16_t *)m_au8FrameBuf[m_u8AdcFillIdx],
                            (uint16_t)ADC_DMA_FRAME_WORDS);
    }
}

/**
 * @brief  Poll SD card DMA write status.
 *         On completion, release the written buffer back to the free pool.
 */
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

        /* Release the buffer even on error so we don't deadlock */
        __disable_irq();
        m_u8QueueHead = (uint8_t)((m_u8QueueHead + 1U) % FRAME_BUF_COUNT);
        if (m_u8QueueCount > 0U)
        {
            m_u8QueueCount--;
        }
        __enable_irq();
        return;
    }

    if (SET == SdCard_IsTxComplete())
    {
        SdCard_ClearDmaState();
        m_u8SdIsBusy = 0U;
        m_u32SuccessfulFrames++;

        __disable_irq();
        m_u8QueueHead = (uint8_t)((m_u8QueueHead + 1U) % FRAME_BUF_COUNT);
        if (m_u8QueueCount > 0U)
        {
            m_u8QueueCount--;
        }
        m_u32FrameCounter++;
        __enable_irq();
    }
}

static void Print_SdRate(void)
{
    uint32_t u32NowTick = SysTick_GetTick();
    uint32_t u32Elapsed = u32NowTick - m_u32LastRateTick;

    if (u32Elapsed >= RATE_PRINT_INTERVAL_MS)
    {
        uint32_t u32FrameDelta = m_u32FrameCounter - m_u32LastRateFrame;
        uint32_t u32BytesPerSec = (u32FrameDelta * SD_BUFFER_SIZE * 1000UL) / u32Elapsed;
        uint32_t u32KiBpsX100 = (u32BytesPerSec * 100UL) / 1024UL;

        DDL_Printf("SDIO Rate: %lu.%02lu KiB/s (%lu B/s) F:%lu D:%lu Q:%u\r\n",
                   (u32KiBpsX100 / 100UL), (u32KiBpsX100 % 100UL), u32BytesPerSec,
                   m_u32FrameCounter, m_u32DroppedFrames, m_u8QueueCount);

        m_u32LastRateTick = u32NowTick;
        m_u32LastRateFrame = m_u32FrameCounter;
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

    if (LL_OK != SysTick_Init(1000UL))
    {
        DDL_Printf("SysTick init failed\r\n");
        system_stop();
    }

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

    /* Start ADC DMA – fills directly into the first frame buffer (zero-copy) */
    if (LL_OK != ADC_DMA_Start((uint16_t *)m_au8FrameBuf[m_u8AdcFillIdx],
                               (uint16_t)ADC_DMA_FRAME_WORDS))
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
    DDL_Printf("SD starts recording (HC32 zero-copy mode)\r\n");

    m_u32LastRateTick = SysTick_GetTick();
    m_u32LastRateFrame = m_u32FrameCounter;

    for (;;)
    {
        Poll_AdcDma();

        if (0U != m_u8AdcDataReady)
        {
            Process_SD_Data();
        }

        Poll_SdDma();

        /* If SD is idle and there are queued frames, start the next write */
        if ((0U == m_u8SdIsBusy) && (m_u8QueueCount > 0U))
        {
            Start_Next_SD_Write();
        }

        Print_SdRate();

        if ((m_u32FrameCounter > 0UL) && ((m_u32FrameCounter % 50UL) == 0UL) &&
            (m_u32FrameCounter != m_u32LastPrintFrame))
        {
            DDL_Printf("F:%lu S:%lu D:%lu Q:%u\r\n",
                       m_u32FrameCounter, m_u32SuccessfulFrames, m_u32DroppedFrames,
                       m_u8QueueCount);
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
