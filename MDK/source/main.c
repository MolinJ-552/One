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
#include "../hardware/CH346.h"
#include "SD.h"
#include "SDIOC_2.h"
#include "adc.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"
#include <string.h>

/*******************************************************************************
 * Local pre-processor symbols/macros ('#define')
 ******************************************************************************/
#define SD_BLOCK_SIZE (512UL)
/* 增大缓冲区: 32KB (63 blocks) */
#define ADC_DMA_FRAME_WORDS (14844UL)
#define ADC_PAYLOAD_SIZE (ADC_DMA_FRAME_WORDS * 2UL)
#define FRAME_HEADER_SIZE (24UL)
#define FRAME_TAIL_SIZE (4UL)
#define FRAME_RAW_SIZE (FRAME_HEADER_SIZE + ADC_PAYLOAD_SIZE + FRAME_TAIL_SIZE)
/* 24B header + full ADC payload + 4B tail = 29716B, rounded to 59 SD blocks. */
#define SD_BUFFER_SIZE (((FRAME_RAW_SIZE + SD_BLOCK_SIZE - 1UL) / SD_BLOCK_SIZE) * SD_BLOCK_SIZE)
#define FRAME_PAYLOAD_OFFSET (FRAME_HEADER_SIZE)
#define FRAME_TAIL_OFFSET (FRAME_PAYLOAD_OFFSET + ADC_PAYLOAD_SIZE)
#define FRAME_PAD_OFFSET (FRAME_TAIL_OFFSET + FRAME_TAIL_SIZE)
#define FRAME_PAD_SIZE (SD_BUFFER_SIZE - FRAME_PAD_OFFSET)
#define FRAME_FLAGS_OK (0UL)
#define FRAME_TAIL_MAGIC (0x0D0A55AAUL)
#define SD_BLOCK_COUNT_PER_FRAME (SD_BUFFER_SIZE / SD_BLOCK_SIZE)
#define MAX_FRAME_COUNT (232029UL)
#define MAX_FRAME_COUNT_TEST (10000UL)
#define RATE_PRINT_INTERVAL_MS (1000UL)
/* Debug switch:
 * 1 = normal mode, sample and push frames to CH346 in real time
 * 0 = sample only, no CH346 streaming (used to verify whether streaming injects noise)
 */
#define RECORD_FIFO_ENABLE (1U)
#define RECORD_SD1_ENABLE (0U)
#define RECORD_SD2_ENABLE (0U)

#define PARA_SPEED_GPIO_PORT GPIO_PORT_B
#define PARA_SPEED_GPIO_PIN GPIO_PIN_10
#define PARA_SPEED_PIN_MASK (0x0400U)
#define POSRB_REG (*(__IO uint16_t *)(&CM_GPIO->POSRB))
#define PORRB_REG (*(__IO uint16_t *)(&CM_GPIO->PORRB))
#define PARA_SPEED_PIN_H() (POSRB_REG = PARA_SPEED_PIN_MASK)
#define PARA_SPEED_PIN_L() (PORRB_REG = PARA_SPEED_PIN_MASK)
#define PARA_SPEED_PIN_T() GPIO_TogglePins(PARA_SPEED_GPIO_PORT, PARA_SPEED_GPIO_PIN)

/* ADC 单通道采样点数: (32256 - 8) / 2 = 16124 */

/* ---- 5-buffer zero-copy ping-pong scheme ----
 * Buffer[0] <-- ADC DMA filling
 * Buffer[1] <-- stamping frame number, queued for SD
 * Buffer[2] <-- SD DMA writing to card
 * Buffer[3..4] <-- spare (absorbs SD/FIFO jitter)
 */
#define FRAME_BUF_COUNT (5U)

/*******************************************************************************
 * Local variable definitions ('static')
 ******************************************************************************/
/* 4 unified frame buffers – ADC DMA writes directly here, SD DMA reads from here */
static uint8_t m_au8FrameBuf[FRAME_BUF_COUNT][SD_BUFFER_SIZE] __attribute__((aligned(4)));

/* Ring-buffer indices into m_au8FrameBuf[] */
static volatile uint8_t m_u8AdcFillIdx = 0U; /* ADC DMA is currently filling this buffer  */
static volatile uint8_t m_u8QueueHead = 0U;  /* next buffer for SD DMA to write            */
static volatile uint8_t m_u8QueueCount = 0U; /* how many buffers are filled & waiting for SD */

/* SD 写状态（替代原来的 g_u8TxCompleteFlag / g_u8RxCompleteFlag /
   g_u8TxRxErrorFlag / m_u8SdIsBusy） */
typedef enum
{
    SD_ST_IDLE = 0U,  /* 空闲，可以发起新写入 */
    SD_ST_BUSY = 1U,  /* DMA 正在写卡 */
    SD_ST_DONE = 2U,  /* DMA 写完成 */
    SD_ST_ERROR = 3U, /* DMA 写出错 */
} en_sd_state_t;

static volatile uint8_t m_u8Sd1State = SD_ST_IDLE;
static volatile uint8_t m_u8Sd2State = SD_ST_IDLE;

static volatile uint8_t m_u8AdcDataReady = 0U; /* ADC DMA transfer complete flag */

static volatile uint32_t m_u32FrameCounter = 0UL;     /* total frames written to SD         */
static volatile uint32_t m_u32DroppedFrames = 0UL;    /* frames dropped (all buffers full)   */
static volatile uint32_t m_u32SuccessfulFrames = 0UL; /* SD DMA write successes              */
static volatile uint32_t m_u32NextWriteBlock = 1UL;   /* next SD block address               */
static volatile uint32_t m_u32FifoFrames = 0UL;       /* frames pushed to CH346 in record mode */

static volatile uint32_t m_u32LastPrintFrame = 0UL; /* last frame number for status print  */
static volatile uint32_t m_u32LastRateTick = 0UL;

/* ---- DWT CYCCNT 微秒级计时 ---- */
static inline void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0UL;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
#define DWT_GetCycles() (DWT->CYCCNT)
#define CYCLES_TO_US(c) ((c) / (SystemCoreClock / 1000000UL)) /* 200MHz -> 1us = 200 cycles */

// PB5 (SD write) 高电平持续时间
uint32_t g_u32startcyc = 0UL;
uint32_t g_u32endcyc = 0UL; /* SD 写入耗时 (cycles) */

// PB6 (ADC frame) 帧周期
static volatile uint32_t m_u32AdcFrameStartCyc = 0UL; /* 上一次 PB6 翻转时刻 (cycles) */
static volatile uint32_t m_u32AdcFrameCycles = 0UL;   /* PB6 两次翻转间隔 (cycles) */
static volatile uint32_t m_u32FifoFrameCycles = 0UL;  /* CH346 write time for one frame */
static volatile uint32_t m_u32AdcDmaDoneCyc = 0UL;    /* DMA complete timestamp */
static volatile uint32_t m_u32AdcRestartDelayCyc = 0UL; /* complete -> next ADC_DMA_Start */
static volatile uint32_t m_u32AdcRestartDelayMaxCyc = 0UL;
static volatile uint64_t m_u64AdcRestartDelayAccCyc = 0ULL;
static volatile uint32_t m_u32AdcRestartDelaySamples = 0UL;

/*******************************************************************************
 * System mode
 ******************************************************************************/
typedef enum
{
    SYS_MODE_INIT = 0,
    SYS_MODE_RECORD,
    SYS_MODE_READOUT,
} en_sys_mode_t;

/*******************************************************************************
 * Local function prototypes ('static')
 ******************************************************************************/
static void App_ClkCfg(void);
static void App_PortCfg(void);
static void Process_SD_Data(void);
static void Start_Next_SD_Write(void);
static void Write_RecordFrameToFifo(uint8_t u8Idx);
static void Poll_AdcDma(void);
static void Poll_SdDma(void);
static void Stamp_FramePacket(uint8_t *pu8Buf, uint32_t u32FrameNo);
static uint32_t Calc_Crc32(const uint8_t *pu8Data, uint32_t u32Len);
static void Put_Le32(uint8_t *pu8Dst, uint32_t u32Value);
static void Check_And_Erase_Cards(void);
static uint8_t Is_Buffer_Empty(const uint8_t *pu8Buf, uint32_t u32Len);
static void Print_PinTiming(void);
static int32_t Wait_SdTransferDone(uint32_t u32TimeoutMs, const char *pcStage);
static void App_ReadoutMode(uint32_t u32FrameCount);

/*******************************************************************************
 * Function implementation - global ('extern') and local ('static')
 ******************************************************************************/
void SysTick_Handler(void)
{
    SysTick_IncTick();
}

static void App_ClkCfg(void)
{
    stc_clock_xtal_init_t stcXtalInit;
    stc_clock_pll_init_t stcMPLLInit;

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
    stc_gpio_init_t stcGpioInit;

    (void)GPIO_StructInit(&stcGpioInit);

    GPIO_REG_Unlock();
    GPIO_AnalogCmd(PARA_SPEED_GPIO_PORT, PARA_SPEED_GPIO_PIN, DISABLE);
    GPIO_SetFunc(PARA_SPEED_GPIO_PORT, PARA_SPEED_GPIO_PIN, GPIO_FUNC_0);

    stcGpioInit.u16PinState = PIN_STAT_RST;
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinOutputType = PIN_OUT_TYPE_CMOS;
    stcGpioInit.u16PinDrv = PIN_HIGH_DRV;
    stcGpioInit.u16Latch = PIN_LATCH_OFF;
    stcGpioInit.u16PullUp = PIN_PU_OFF;
    stcGpioInit.u16Invert = PIN_INVT_OFF;
    stcGpioInit.u16ExtInt = PIN_EXTINT_OFF;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(PARA_SPEED_GPIO_PORT, PARA_SPEED_GPIO_PIN, &stcGpioInit);
    PARA_SPEED_PIN_L();
    // GPIO_REG_Lock();
}

static void Put_Le32(uint8_t *pu8Dst, uint32_t u32Value)
{
    pu8Dst[0] = (uint8_t)(u32Value & 0xFFUL);
    pu8Dst[1] = (uint8_t)((u32Value >> 8U) & 0xFFUL);
    pu8Dst[2] = (uint8_t)((u32Value >> 16U) & 0xFFUL);
    pu8Dst[3] = (uint8_t)((u32Value >> 24U) & 0xFFUL);
}

static uint32_t Calc_Crc32(const uint8_t *pu8Data, uint32_t u32Len)
{
    static const uint32_t au32Crc32Nibble[16] = {
        0x00000000UL, 0x1DB71064UL, 0x3B6E20C8UL, 0x26D930ACUL,
        0x76DC4190UL, 0x6B6B51F4UL, 0x4DB26158UL, 0x5005713CUL,
        0xEDB88320UL, 0xF00F9344UL, 0xD6D6A3E8UL, 0xCB61B38CUL,
        0x9B64C2B0UL, 0x86D3D2D4UL, 0xA00AE278UL, 0xBDBDF21CUL,
    };
    uint32_t u32Crc = 0xFFFFFFFFUL;
    uint32_t i;

    for (i = 0UL; i < u32Len; i++)
    {
        u32Crc ^= pu8Data[i];
        u32Crc = (u32Crc >> 4U) ^ au32Crc32Nibble[u32Crc & 0x0FUL];
        u32Crc = (u32Crc >> 4U) ^ au32Crc32Nibble[u32Crc & 0x0FUL];
    }

    return ~u32Crc;
}

static void Stamp_FramePacket(uint8_t *pu8Buf, uint32_t u32FrameNo)
{
    static const uint8_t au8Magic[8] = {'H', 'C', '3', '2', 'A', 'D', 'C', '1'};
    uint32_t u32Crc;

    memcpy(pu8Buf, au8Magic, sizeof(au8Magic));
    u32Crc = Calc_Crc32(&pu8Buf[FRAME_PAYLOAD_OFFSET], ADC_PAYLOAD_SIZE);

    Put_Le32(&pu8Buf[8], u32FrameNo);
    Put_Le32(&pu8Buf[12], ADC_PAYLOAD_SIZE);
    Put_Le32(&pu8Buf[16], u32Crc);
    Put_Le32(&pu8Buf[20], FRAME_FLAGS_OK);
    Put_Le32(&pu8Buf[FRAME_TAIL_OFFSET], FRAME_TAIL_MAGIC);

#if (FRAME_PAD_SIZE > 0UL)
    memset(&pu8Buf[FRAME_PAD_OFFSET], 0, FRAME_PAD_SIZE);
#endif
}

static void Write_RecordFrameToFifo(uint8_t u8Idx)
{
#if (RECORD_FIFO_ENABLE != 0U)
    uint32_t u32StartCyc;

    u32StartCyc = DWT_GetCycles();
    PARA_SPEED_PIN_H();
    Para_Host_WriteSDFrame(m_au8FrameBuf[u8Idx], SD_BUFFER_SIZE);
    PARA_SPEED_PIN_L();

    m_u32FifoFrameCycles = DWT_GetCycles() - u32StartCyc;
    m_u32FifoFrames++;
#else
    (void)u8Idx;
#endif
}

static void Process_SD_Data(void)
{
    uint8_t u8DoneIdx;

    m_u8AdcDataReady = 0U;
    u8DoneIdx = (uint8_t)((m_u8AdcFillIdx + FRAME_BUF_COUNT - 1U) % FRAME_BUF_COUNT);
    Stamp_FramePacket(m_au8FrameBuf[u8DoneIdx], m_u32FrameCounter);

    __disable_irq();
    m_u8QueueCount++;
    __enable_irq();

#if (RECORD_SD1_ENABLE == 0U)
    Start_Next_SD_Write();
#else
    if (SD_ST_IDLE == m_u8Sd1State
#if (RECORD_SD2_ENABLE != 0U)
        && (SD_ST_IDLE == m_u8Sd2State)
#endif
    )
    {
        Start_Next_SD_Write();
    }
#endif
}

static void Start_Next_SD_Write(void)
{
    uint8_t u8Idx;
#if (RECORD_SD1_ENABLE != 0U)
    uint32_t u32BlockAddr;
#endif

    if ((0U == m_u8QueueCount)
#if (RECORD_SD1_ENABLE != 0U)
        || (SD_ST_IDLE != m_u8Sd1State)
#endif
#if (RECORD_SD2_ENABLE != 0U)
        || (SD_ST_IDLE != m_u8Sd2State)
#endif
    )
    {
        return;
    }

    __disable_irq();
    u8Idx = m_u8QueueHead;
#if (RECORD_SD1_ENABLE != 0U)
    u32BlockAddr = m_u32NextWriteBlock;
#endif
    __enable_irq();

#if (RECORD_SD1_ENABLE == 0U)
    Write_RecordFrameToFifo(u8Idx);
    m_u32FrameCounter++;

    __disable_irq();
    m_u8QueueHead = (uint8_t)((m_u8QueueHead + 1U) % FRAME_BUF_COUNT);
    if (m_u8QueueCount > 0U)
    {
        m_u8QueueCount--;
    }
    __enable_irq();
    return;
#else
    /* Keep the real-time FIFO push away from SD DMA bus traffic. */
    Write_RecordFrameToFifo(u8Idx);

    m_u8Sd1State = SD_ST_BUSY;
#if (RECORD_SD2_ENABLE != 0U)
    m_u8Sd2State = SD_ST_BUSY;
#endif

    g_u32startcyc = DWT_GetCycles();
    SD1_SPEED_PIN_H();
#if (RECORD_SD2_ENABLE != 0U)
    SD2_SPEED_PIN_H();
#endif

    if (LL_OK != SdCard_WriteBlocksDMA(u32BlockAddr, (uint16_t)SD_BLOCK_COUNT_PER_FRAME, m_au8FrameBuf[u8Idx]))
    {
        m_u8Sd1State = SD_ST_ERROR;
        SD1_SPEED_PIN_L();
    }

#if (RECORD_SD2_ENABLE != 0U)
    if (LL_OK != Sd2Card_WriteBlocksDMA(u32BlockAddr, (uint16_t)SD_BLOCK_COUNT_PER_FRAME, m_au8FrameBuf[u8Idx]))
    {
        m_u8Sd2State = SD_ST_ERROR;
        SD2_SPEED_PIN_L();
    }
#endif

    if ((SD_ST_BUSY == m_u8Sd1State)
#if (RECORD_SD2_ENABLE != 0U)
        || (SD_ST_BUSY == m_u8Sd2State)
#endif
    )
    {
        m_u32NextWriteBlock += SD_BLOCK_COUNT_PER_FRAME;
    }
    else
    {
        m_u32DroppedFrames++;
    }
#endif
}

static void Poll_AdcDma(void)
{
    uint8_t u8NextIdx;

    if (SET == ADC_DMA_IsTransferComplete())
    {
        uint32_t u32Now = DWT_GetCycles();
        ADC_DMA_ClearTransferCompleteFlag();
        m_u32AdcDmaDoneCyc = u32Now;
        m_u32AdcFrameCycles = u32Now - m_u32AdcFrameStartCyc;
        m_u32AdcFrameStartCyc = u32Now;
        GPIO_TogglePins(ADC_SPEED_GPIO_PORT, ADC_SPEED_GPIO_PIN);

        u8NextIdx = (uint8_t)((m_u8AdcFillIdx + 1U) % FRAME_BUF_COUNT);
        if (m_u8QueueCount >= (FRAME_BUF_COUNT - 1U))
        {
            m_u32DroppedFrames++;
            m_u32AdcRestartDelayCyc = DWT_GetCycles() - m_u32AdcDmaDoneCyc;
            if (m_u32AdcRestartDelayCyc > m_u32AdcRestartDelayMaxCyc)
            {
                m_u32AdcRestartDelayMaxCyc = m_u32AdcRestartDelayCyc;
            }
            m_u64AdcRestartDelayAccCyc += m_u32AdcRestartDelayCyc;
            m_u32AdcRestartDelaySamples++;
            (void)ADC_DMA_Start((uint16_t *)&m_au8FrameBuf[m_u8AdcFillIdx][FRAME_PAYLOAD_OFFSET],
                                (uint16_t)ADC_DMA_FRAME_WORDS);
            return;
        }

        m_u8AdcDataReady = 1U;
        m_u8AdcFillIdx = u8NextIdx;
        m_u32AdcRestartDelayCyc = DWT_GetCycles() - m_u32AdcDmaDoneCyc;
        if (m_u32AdcRestartDelayCyc > m_u32AdcRestartDelayMaxCyc)
        {
            m_u32AdcRestartDelayMaxCyc = m_u32AdcRestartDelayCyc;
        }
        m_u64AdcRestartDelayAccCyc += m_u32AdcRestartDelayCyc;
        m_u32AdcRestartDelaySamples++;
        (void)ADC_DMA_Start((uint16_t *)&m_au8FrameBuf[m_u8AdcFillIdx][FRAME_PAYLOAD_OFFSET],
                            (uint16_t)ADC_DMA_FRAME_WORDS);
    }
}

void SD_TxCompleteCallback(stc_sd_handle_t *handle)
{
    if (handle == SdioCard_GetHandle())
    {
        m_u8Sd1State = SD_ST_DONE;
        SD1_SPEED_PIN_L();
    }
    else if (handle == Sdio2Card_GetHandle())
    {
        m_u8Sd2State = SD_ST_DONE;
        SD2_SPEED_PIN_L();
    }

    if ((SD_ST_BUSY != m_u8Sd1State)
#if (RECORD_SD2_ENABLE != 0U)
        && (SD_ST_BUSY != m_u8Sd2State)
#endif
    )
    {
        g_u32endcyc = DWT_GetCycles() - g_u32startcyc;
    }
}

void SD_RxCompleteCallback(stc_sd_handle_t *handle)
{
    if (handle == SdioCard_GetHandle())
    {
        m_u8Sd1State = SD_ST_DONE;
    }
    else if (handle == Sdio2Card_GetHandle())
    {
        m_u8Sd2State = SD_ST_DONE;
    }
}

void SD_ErrorCallback(stc_sd_handle_t *handle)
{
    if (handle == SdioCard_GetHandle())
    {
        m_u8Sd1State = SD_ST_ERROR;
        SD1_SPEED_PIN_L();
    }
    else if (handle == Sdio2Card_GetHandle())
    {
        m_u8Sd2State = SD_ST_ERROR;
        SD2_SPEED_PIN_L();
    }
}

static void Poll_SdDma(void)
{
    if ((SD_ST_BUSY != m_u8Sd1State) && (SD_ST_IDLE != m_u8Sd1State)
#if (RECORD_SD2_ENABLE != 0U)
        && (SD_ST_BUSY != m_u8Sd2State) && (SD_ST_IDLE != m_u8Sd2State)
#endif
    )
    {
        if (SD_ST_DONE == m_u8Sd1State
#if (RECORD_SD2_ENABLE != 0U)
            && (SD_ST_DONE == m_u8Sd2State)
#endif
        )
        {
            m_u32SuccessfulFrames++;
            m_u32FrameCounter++;
        }
        else
        {
            m_u32DroppedFrames++;
        }

        __disable_irq();
        m_u8QueueHead = (uint8_t)((m_u8QueueHead + 1U) % FRAME_BUF_COUNT);
        if (m_u8QueueCount > 0U)
        {
            m_u8QueueCount--;
        }
        __enable_irq();

        m_u8Sd1State = SD_ST_IDLE;
#if (RECORD_SD2_ENABLE != 0U)
        m_u8Sd2State = SD_ST_IDLE;
#endif
    }
}

static void Print_PinTiming(void)
{
    uint32_t u32NowTick = SysTick_GetTick();
    uint32_t u32Elapsed = u32NowTick - m_u32LastRateTick;
    uint32_t u32AvgRestartDelayUs = 0UL;

    if (u32Elapsed >= RATE_PRINT_INTERVAL_MS)
    {
        if (m_u32AdcRestartDelaySamples > 0UL)
        {
            u32AvgRestartDelayUs =
                CYCLES_TO_US((uint32_t)(m_u64AdcRestartDelayAccCyc / m_u32AdcRestartDelaySamples));
        }
        DDL_Printf("SD:%lu us  PB5(ADC):%lu us  PB10(FIFO):%lu us  GAP avg:%lu us max:%lu us  F:%lu FF:%lu D:%lu Q:%u\r\n",
                   CYCLES_TO_US(g_u32endcyc), CYCLES_TO_US(m_u32AdcFrameCycles),
                   CYCLES_TO_US(m_u32FifoFrameCycles), u32AvgRestartDelayUs,
                   CYCLES_TO_US(m_u32AdcRestartDelayMaxCyc), m_u32FrameCounter, m_u32FifoFrames,
                   m_u32DroppedFrames, m_u8QueueCount);
        m_u64AdcRestartDelayAccCyc = 0ULL;
        m_u32AdcRestartDelaySamples = 0UL;
        m_u32AdcRestartDelayMaxCyc = 0UL;
        m_u32LastRateTick = u32NowTick;
    }
}

static uint8_t Is_Buffer_Empty(const uint8_t *pu8Buf, uint32_t u32Len)
{
    uint32_t i;

    for (i = 0U; i < u32Len; i++)
    {
        if ((pu8Buf[i] != 0x00U) && (pu8Buf[i] != 0xFFU))
        {
            return 0U;
        }
    }

    return 1U;
}

static void Check_And_Erase_Cards(void)
{
    uint8_t u8S1DataFound = 0U;
    uint8_t *pu8TmpBuf = m_au8FrameBuf[0];
#if (RECORD_SD2_ENABLE != 0U)
    uint8_t u8S2DataFound = 0U;
#endif

    DDL_Printf("Checking cards for existing data...\r\n");

    if (LL_OK == SD_ReadBlocks(SdioCard_GetHandle(), 1UL, 1U, pu8TmpBuf, 2000UL))
    {
        if (0U == Is_Buffer_Empty(pu8TmpBuf, 512U))
        {
            u8S1DataFound = 1U;
            DDL_Printf("SD1: Data detected at Block 1\r\n");
        }
    }

#if (RECORD_SD2_ENABLE != 0U)
    if (LL_OK == SD_ReadBlocks(Sdio2Card_GetHandle(), 1UL, 1U, pu8TmpBuf, 2000UL))
    {
        if (0U == Is_Buffer_Empty(pu8TmpBuf, 512U))
        {
            u8S2DataFound = 1U;
            DDL_Printf("SD2: Data detected at Block 1\r\n");
        }
    }
#endif

    if ((1U == u8S1DataFound)
#if (RECORD_SD2_ENABLE != 0U)
        || (1U == u8S2DataFound)
#endif
    )
    {
        uint32_t u32LastTick = SysTick_GetTick();
        DDL_Printf("Existing data found! Waiting for PA5 button press to Erase...\r\n");

        while (PIN_SET == ERASE_CTL_PIN_READ())
        {
            if ((SysTick_GetTick() - u32LastTick) >= 500UL)
            {
                LED2_PIN_T();
                u32LastTick = SysTick_GetTick();
            }
        }

        DDL_Printf("Erase triggered. Erasing cards, please wait...\r\n");
        LED2_PIN_H();

        if (1U == u8S1DataFound)
        {
            stc_sd_card_info_t stcInfo;
            SD_GetCardInfo(SdioCard_GetHandle(), &stcInfo);
            DDL_Printf("Erasing SD1 (%lu blocks)...\r\n", stcInfo.u32BlockNum);
            SD_Erase(SdioCard_GetHandle(), 0UL, stcInfo.u32BlockNum - 1U);
        }

#if (RECORD_SD2_ENABLE != 0U)
        if (1U == u8S2DataFound)
        {
            stc_sd_card_info_t stcInfo;
            SD_GetCardInfo(Sdio2Card_GetHandle(), &stcInfo);
            DDL_Printf("Erasing SD2 (%lu blocks)...\r\n", stcInfo.u32BlockNum);
            SD_Erase(Sdio2Card_GetHandle(), 0UL, stcInfo.u32BlockNum - 1U);
        }
#endif

        LED2_PIN_L();
        DDL_Printf("Erase complete.\r\n");
    }
    else
    {
        DDL_Printf("Cards are empty. Starting collection directly.\r\n");
    }
}

static int32_t Wait_SdTransferDone(uint32_t u32TimeoutMs, const char *pcStage)
{
    stc_sd_handle_t *pstcSdHandle;
    volatile uint8_t *pu8SdState;
    uint32_t u32StartCyc;
    uint32_t u32TimeoutCyc;

    if (SD_ST_BUSY == m_u8Sd1State)
    {
        pstcSdHandle = SdioCard_GetHandle();
        pu8SdState = &m_u8Sd1State;
    }
    else if (SD_ST_BUSY == m_u8Sd2State)
    {
        pstcSdHandle = Sdio2Card_GetHandle();
        pu8SdState = &m_u8Sd2State;
    }
    else
    {
        return LL_OK;
    }

    u32StartCyc = DWT_GetCycles();
    u32TimeoutCyc = (SystemCoreClock / 1000UL) * u32TimeoutMs;

    while (SD_ST_BUSY == *pu8SdState)
    {
        uint16_t u16IntStatus = SDIOC_GetIntStatus(pstcSdHandle->SDIOCx,
                                                   (SDIOC_INT_FLAG_TC | SDIOC_INT_DEBESEN |
                                                    SDIOC_INT_DCESEN | SDIOC_INT_DTOESEN));

        if (RESET != u16IntStatus)
        {
            SD_IRQHandler(pstcSdHandle);
        }

        if ((DWT_GetCycles() - u32StartCyc) >= u32TimeoutCyc)
        {
            uint32_t u32ErrCode = 0UL;
            uint32_t u32HostStat = SDIOC_GetHostStatus(pstcSdHandle->SDIOCx,
                                                       (SDIOC_HOST_FLAG_BRE | SDIOC_HOST_FLAG_BWE));
            (void)SD_GetErrorCode(pstcSdHandle, &u32ErrCode);
            DDL_Printf("SD wait timeout at %s, err=0x%08lX, ctx=0x%08lX, int=0x%04X, host=0x%08lX\r\n",
                       (NULL != pcStage) ? pcStage : "?",
                       u32ErrCode,
                       pstcSdHandle->u32Context,
                       (unsigned int)u16IntStatus,
                       u32HostStat);
            *pu8SdState = SD_ST_ERROR;
            return LL_ERR_TIMEOUT;
        }
    }

    return (SD_ST_DONE == *pu8SdState) ? LL_OK : LL_ERR;
}

void system_stop(void)
{
    TMR4_Stop(CM_TMR4_1);
    ADC_Stop(CM_ADC1);
    (void)DMA_ChCmd(CM_DMA2, DMA_CH0, DISABLE);
    DDL_Printf("System stopped\r\n");
    for (;;)
    {
        LED2_PIN_T();
        DDL_DelayMS(500);
    }
}

static void App_ReadoutCard(uint32_t u32FrameCount,
                            const char *pcCardName,
                            int32_t (*pfnReadBlocks)(uint32_t, uint16_t, uint8_t *),
                            volatile uint8_t *pu8SdState)
{
    uint32_t u32Frame;
    uint32_t u32BlockAddr;
    uint32_t u32T0;
    uint32_t u32ParaCyc = 0UL;
    uint32_t u32WaitCyc = 0UL;
    uint32_t u32StatFrame = 0UL;
    int32_t i32Ret;

#if 0
    uint16_t u16count = 0U;
    uint8_t u8CurBuf = 0U;

    if ((0U == u32FrameCount) || (NULL == pfnReadBlocks) || (NULL == pu8SdState))
    {
        return;
    }
    while (1)
    {
        for (uint16_t i=0;i<10u;i++)
        {
            memset(m_au8FrameBuf[u8CurBuf], i, SD_BUFFER_SIZE);
            Para_Host_WriteSDFrame(m_au8FrameBuf[u8CurBuf], SD_BUFFER_SIZE);
        }
        u16count++;
        if (u16count > 100U)
        {
            DDL_Printf("u16count: %u\r\n", u16count);
            u16count = 0U;
        }
    }
#endif
    DDL_Printf("Reading %s...\r\n", pcCardName);

    u32BlockAddr = 1UL;
    *pu8SdState = SD_ST_BUSY;
    i32Ret = pfnReadBlocks(u32BlockAddr, (uint16_t)SD_BLOCK_COUNT_PER_FRAME, m_au8FrameBuf[0]);
    if (LL_OK != i32Ret)
    {
        *pu8SdState = SD_ST_ERROR;
    }
    else if (LL_OK != Wait_SdTransferDone(2000UL, pcCardName))
    {
        i32Ret = LL_ERR;
    }

    for (u32Frame = 0UL; u32Frame < u32FrameCount; u32Frame++)
    {
        uint8_t u8CurBuf = (uint8_t)(u32Frame % 2UL);
        uint8_t u8NextBuf = (uint8_t)((u32Frame + 1UL) % 2UL);
        int32_t i32CurRet = i32Ret;

        if ((u32Frame + 1UL) < u32FrameCount)
        {
            uint32_t u32NextBlockAddr = 1UL + ((u32Frame + 1UL) * SD_BLOCK_COUNT_PER_FRAME);
            *pu8SdState = SD_ST_BUSY;
            i32Ret = pfnReadBlocks(u32NextBlockAddr,
                                   (uint16_t)SD_BLOCK_COUNT_PER_FRAME,
                                   m_au8FrameBuf[u8NextBuf]);
            if (LL_OK != i32Ret)
            {
                *pu8SdState = SD_ST_ERROR;
            }
        }

        if (LL_OK == i32CurRet)
        {
            u32T0 = DWT_GetCycles();
            PARA_SPEED_PIN_H();
            Para_Host_WriteSDFrame(m_au8FrameBuf[u8CurBuf], SD_BUFFER_SIZE);
            PARA_SPEED_PIN_L();
            u32ParaCyc += DWT_GetCycles() - u32T0;
        }
        else
        {
            m_u32DroppedFrames++;
            DDL_Printf("%s read error at frame %lu\r\n", pcCardName, u32Frame);
        }

        if ((u32Frame + 1UL) < u32FrameCount)
        {
            u32T0 = DWT_GetCycles();
            if (LL_OK != Wait_SdTransferDone(2000UL, pcCardName))
            {
                *pu8SdState = SD_ST_ERROR;
            }
            u32WaitCyc += DWT_GetCycles() - u32T0;
            if (*pu8SdState == SD_ST_ERROR)
            {
                i32Ret = LL_ERR;
            }
        }

        if ((u32Frame % 100UL) == 0UL)
        {
            uint32_t u32Frames = u32Frame - u32StatFrame;
            if (0U == u32Frames)
            {
                u32Frames = 1U;
            }

            DDL_Printf("%s: %lu / %lu | Para:%lu ms  SD_wait:%lu ms\r\n",
                       pcCardName,
                       u32Frame,
                       u32FrameCount,
                       CYCLES_TO_US(u32ParaCyc / u32Frames) / 1000UL,
                       CYCLES_TO_US(u32WaitCyc / u32Frames) / 1000UL);
            u32ParaCyc = 0UL;
            u32WaitCyc = 0UL;
            u32StatFrame = u32Frame;
            LED_PIN_T();
        }
    }

    DDL_Printf("%s done: %lu frames\r\n", pcCardName, u32FrameCount);
}

static void App_Ch346WriteOnlyTest(void)
{
    uint16_t i;
    uint16_t j;

    DDL_Printf("=== CH346 WRITE ONLY TEST ===\r\n");

    LL_PERIPH_WE(LL_PERIPH_ALL);
    Para_GPIO_Init();
    Para_DMA_Init();
    Para_Host_ResetOfs();

    deal = 0U;
    load = 0U;

    for (i = 0U; i < CH346_BLKNUM; ++i)
    {
        para_t[i].len = 512U;
        for (j = 0U; j < 512U; ++j)
        {
            para_t[i].buf[j] = (uint8_t)j;
        }
    }

    for (;;)
    {
        if (WRNF_IS_LO())
        {
            *(uint32_t *)para_t[deal & CH346_BLKMASK].buf = __REV(deal >> 4);
            Para_Host_Write();
            deal++;

            if ((deal % 64U) == 0U)
            {
                DDL_Printf("CH346 test blocks sent: %lu\r\n", deal);
                LED_PIN_T();
            }
        }
    }
}

static void App_ReadoutMode(uint32_t u32FrameCount)
{
    DDL_Printf("=== READOUT MODE ===\r\n");
    DDL_Printf("Frame count: %lu, Frame size: %lu bytes\r\n", u32FrameCount, SD_BUFFER_SIZE);

    LL_PERIPH_WE(LL_PERIPH_ALL);
    Para_GPIO_Init();
    Para_DMA_Init();
    DWT_Init();
    Para_Host_ResetOfs();

    deal = 0U;
    load = 0U;

    if (0U == u32FrameCount)
    {
        DDL_Printf("No frame requested.\r\n");
        Para_DMA_Stop();
        LED_PIN_H();
        for (;;)
        {
            DDL_DelayMS(1000UL);
        }
    }

    App_ReadoutCard(u32FrameCount, "SD1", SdCard_ReadBlocksDMA, &m_u8Sd1State);
    // App_ReadoutCard(u32FrameCount, "SD2", Sd2Card_ReadBlocksDMA, &m_u8Sd2State);

    Para_DMA_Stop();
    DDL_Printf("=== READOUT COMPLETE ===\r\n");

    LED_PIN_H();
    for (;;)
    {
        DDL_DelayMS(1000UL);
    }
}

static void App_RecordMode(void)
{
    /* 检查数据并根据需要擦除 (PA5 控制) */
#if (RECORD_SD1_ENABLE != 0U)
    Check_And_Erase_Cards();
#else
    DDL_Printf("SD1 write disabled: skip card erase/check\r\n");
#endif

    ADC_Config();
    ADC_DMA_Config();

#if (RECORD_FIFO_ENABLE != 0U)
    DDL_Printf("Record FIFO path enabled\r\n");
    Para_GPIO_Init();
    Para_DMA_Init();
    Para_Host_ResetOfs();
    deal = 0U;
    load = 0U;
#endif

    /* Start ADC DMA – fills directly into the first frame buffer (zero-copy) */
    if (LL_OK != ADC_DMA_Start((uint16_t *)&m_au8FrameBuf[m_u8AdcFillIdx][FRAME_PAYLOAD_OFFSET],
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

    /* TIM4 必须在 ADC DMA 完全就绪之后才启动，
       否则 DMA 目标地址=0 / 传输数=0 时就开始触发，导致 DMA 异常 */
    TIM_Config();
    LL_PERIPH_WP(LL_PERIPH_ALL);
    DDL_Printf("ADC/FIFO recording starts (SD1 write %s)\r\n",
#if (RECORD_SD1_ENABLE != 0U)
               "enabled"
#else
               "disabled"
#endif
    );

    /* 打印调试信息确认频率和位宽 */
    {
        DDL_Printf("System Clock: %lu Hz\r\n", SystemCoreClock);
#if (RECORD_SD1_ENABLE != 0U)
        {
            stc_sd_card_status_t stcStatus1;
            SD_GetCardStatus(SdioCard_GetHandle(), &stcStatus1);
            DDL_Printf("SD1 Bus Width: %d (2=4bit, 0=1bit)\r\n", stcStatus1.u8DataBusWidth);
        }
#endif
#if (RECORD_SD2_ENABLE != 0U)
        {
            stc_sd_card_status_t stcStatus2;
            SD_GetCardStatus(Sdio2Card_GetHandle(), &stcStatus2);
            DDL_Printf("SD2 Bus Width: %d (2=4bit, 0=1bit)\r\n", stcStatus2.u8DataBusWidth);
        }
#endif
    }

    DWT_Init();
    m_u32LastRateTick = SysTick_GetTick();
    m_u32AdcFrameStartCyc = DWT_GetCycles();

    for (;;)
    {
        Poll_AdcDma();

        if (0U != m_u8AdcDataReady)
        {
            Process_SD_Data();
        }

#if (RECORD_SD1_ENABLE != 0U)
        Poll_SdDma();

        /* If SD is idle and there are queued frames, start the next write */
        if ((SD_ST_IDLE == m_u8Sd1State)
#if (RECORD_SD2_ENABLE != 0U)
            && (SD_ST_IDLE == m_u8Sd2State)
#endif
            && (m_u8QueueCount > 0U))
        {
            Start_Next_SD_Write();
        }
#endif

        if ((m_u32FrameCounter > 0UL) && ((m_u32FrameCounter % 50UL) == 0UL) &&
            (m_u32FrameCounter != m_u32LastPrintFrame))
        {
            LED_PIN_T();
            Print_PinTiming();
            m_u32LastPrintFrame = m_u32FrameCounter;
        }

        if (m_u32FrameCounter >= MAX_FRAME_COUNT)
        {
            DDL_Printf("All finished!");
            DDL_Printf("F:%lu FF:%lu D:%lu Q:%u\r\n",
                       m_u32FrameCounter, m_u32FifoFrames, m_u32DroppedFrames, m_u8QueueCount);
            system_stop();
        }
    }
}

int32_t main(void)
{
    stc_sd_handle_t *pstcSdHandle;
    en_sys_mode_t enMode = SYS_MODE_INIT;
    uint32_t u32WaitStart;
    uint32_t u32ReadFrames = 0UL;

    LL_PERIPH_WE(LL_PERIPH_ALL);
    App_ClkCfg();
    App_PortCfg();

    gpio_init();
    USART_Init();

    if (LL_OK != SysTick_Init(1000UL))
    {
        DDL_Printf("SysTick init failed\r\n");
        system_stop();
    }

    // /* SD卡初始化 (两种模式都需要) */
    // pstcSdHandle = Sdio2Card_GetHandle();
    // if (LL_OK != Sdio2Card_Init(pstcSdHandle))
    // {
    //     DDL_Printf("SD2 init failed\r\n");
    //     system_stop();
    // }

    pstcSdHandle = SdioCard_GetHandle();
    if (LL_OK != SdioCard_Init(pstcSdHandle))
    {
        DDL_Printf("SD1 init failed\r\n");
        system_stop();
    }

    /* ========== 模式选择 ==========
     * 启用USART RX中断，等待上位机命令 (3秒超时)
     * 收到 "RD" + 4字节帧数 → 读取模式
     * 收到 "RC"             → 记录模式
     * 超时无命令             → 记录模式 (默认)
     */
    DDL_Printf("Waiting for host command (3s timeout)...\r\n");
    DDL_Printf("  Send 'RD' + 4-byte LE frame count for READOUT\r\n");
    DDL_Printf("  Send 'RC' for RECORD (or wait for timeout)\r\n");

    USART_EnableRxInt();
    u32WaitStart = SysTick_GetTick();

    while ((SysTick_GetTick() - u32WaitStart) < 10000UL)
    {
        if (0U != USART_HasCommand())
        {
            break;
        }
        /* LED闪烁表示等待状态 */
        if (((SysTick_GetTick() - u32WaitStart) % 200UL) < 100UL)
        {
            LED3_PIN_H();
        }
        else
        {
            LED3_PIN_L();
        }
    }
    LED3_PIN_L();

    /* 判断模式 */
    if ((0U != USART_HasCommand()) && (USART_CMD_READOUT == USART_GetCommand()))
    {
        enMode = SYS_MODE_READOUT;
        u32ReadFrames = USART_GetReadFrameCount();
        DDL_Printf(">>> READOUT mode selected, frames=%lu\r\n", u32ReadFrames);
    }
    else
    {
        enMode = SYS_MODE_RECORD;
        DDL_Printf(">>> RECORD mode selected\r\n");
    }

    /* ========== 进入对应模式 ========== */
    if (SYS_MODE_READOUT == enMode)
    {
        /* 读取模式: 不启动ADC/TIM4, 直接读SD→CH346 */
        App_ReadoutMode(u32ReadFrames);
    }
    else
    {
        /* 记录模式: 启动ADC+TIM4, SD写入 */
        LL_PERIPH_WE(LL_PERIPH_ALL);
        App_RecordMode();
    }
}

/*******************************************************************************
 * EOF
 ******************************************************************************/
