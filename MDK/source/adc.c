#include "adc.h"
#include "hc32_ll_gpio.h"
#include "main.h"

/* SDIO transfer mode */
#define ADC_TRANS_BLOCK_MD_POLLING (0U)
#define ADC_TRANS_BLOCK_MD_INT (1U)
#define ADC_TRANS_BLOCK_MD_DMA (2U)
#define ADC_TRANS_BLOCK_MD (ADC_TRANS_BLOCK_MD_DMA)

/* ADC1 pins moved off PC0~PC7 so CH346 FIFO can own PORTC data bus. */
#define ADC_PORT (GPIO_PORT_A)
#define ADC_PIN (GPIO_PIN_01 | GPIO_PIN_02 | GPIO_PIN_07)

/* ADC DMA configuration define */
#define ADC_DMA_UNIT (CM_DMA2)
#define ADC_DMA_CLK (FCG0_PERIPH_DMA2 | FCG0_PERIPH_AOS)
#define ADC_DMA_PERIPH_CLK (FCG0_PERIPH_DMA2)
#define ADC_DMA_CH (DMA_CH0)
#define ADC_DMA_TRIG_CH (AOS_DMA2_0)
#define ADC_DMA_TRIG_SRC (EVT_SRC_ADC1_EOCA)
#define ADC_DMA_OS_TRIG_SEL (AOS_DMA2_0)
#define ADC_DMA_TRIG_EVT (EVT_SRC_ADC1_EOCA)

/* ADC DMA interrupt configuration */
#define ADC_DMA_TC_INT_SRC (INT_SRC_DMA2_TC0)
#define ADC_DMA_TC_IRQn (INT004_IRQn)

/* ADC unit definitions */
#define ADC_UNIT (CM_ADC1)
#define ADC_FCG_ENABLE() (FCG_Fcg3PeriphClockCmd(FCG3_PERIPH_ADC1, ENABLE))

/* ADC channel definition */
#define ADC_CH_START (ADC_MX_CH1 | ADC_MX_CH2 | ADC_MX_CH3)
#define ADC_MX_CH (ADC_MX_CH1 | ADC_MX_CH2 | ADC_MX_CH3)
/* Use a longer sample window to reduce channel-to-channel charge coupling on
 * multi-channel scans, especially when source impedance is not very low. */
#define ADC_SAMPLE_TIME (79U)

static uint16_t *m_pu16DmaDest = NULL;
static volatile uint8_t m_u8DmaTcFlag = 0U;
static uint8_t m_u8TcHwWarned = 0U;

static void ADC_DMA_TC_IrqCallback(void);

void ADC_Config(void)
{
    stc_adc_init_t stcAdcInit;
    stc_gpio_init_t stcGpioInit;

    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_ANALOG;
    (void)GPIO_Init(ADC_PORT, ADC_PIN, &stcGpioInit);

    ADC_FCG_ENABLE();

    (void)ADC_StructInit(&stcAdcInit);
    stcAdcInit.u16ScanMode = ADC_MD_SEQA_SINGLESHOT;
    (void)ADC_Init(ADC_UNIT, &stcAdcInit);
    ADC_SetSampleTime(ADC_UNIT, ADC_CH1, ADC_SAMPLE_TIME);
    ADC_SetSampleTime(ADC_UNIT, ADC_CH2, ADC_SAMPLE_TIME);
    ADC_SetSampleTime(ADC_UNIT, ADC_CH3, ADC_SAMPLE_TIME);
    ADC_ChRemap(ADC_UNIT, ADC_CH3, ADC1_PIN_PA7);

    FCG_Fcg0PeriphClockCmd(FCG0_PERIPH_AOS, ENABLE);

    ADC_TriggerConfig(ADC_UNIT, ADC_SEQ_A, ADC_HARDTRIG_EVT0);
    AOS_SetTriggerEventSrc(AOS_ADC1_0, EVT_SRC_TMR4_1_SCMP0);
    ADC_TriggerCmd(ADC_UNIT, ADC_SEQ_A, ENABLE);
    ADC_MxChCmd(ADC_UNIT, ADC_SEQ_A, ADC_MX_CH, ENABLE);
}

#if (ADC_TRANS_BLOCK_MD == ADC_TRANS_BLOCK_MD_DMA)
void ADC_DMA_Config(void)
{
    stc_dma_init_t stcAdcDmaInit;
    stc_dma_repeat_init_t stcDmaRepeatInit;

    FCG_Fcg0PeriphClockCmd(ADC_DMA_CLK, ENABLE);
    (void)DMA_StructInit(&stcAdcDmaInit);
    stcAdcDmaInit.u32IntEn = DMA_INT_DISABLE;
    stcAdcDmaInit.u32DataWidth = DMA_DATAWIDTH_16BIT;
    stcAdcDmaInit.u32SrcAddrInc = DMA_SRC_ADDR_INC;
    stcAdcDmaInit.u32DestAddrInc = DMA_DEST_ADDR_INC;
    stcAdcDmaInit.u32SrcAddr = (uint32_t)(&ADC_UNIT->DR1);
    stcAdcDmaInit.u32DestAddr = 0UL;
    stcAdcDmaInit.u32BlockSize = 3U;
    stcAdcDmaInit.u32TransCount = 0U;
    if (LL_OK != DMA_Init(ADC_DMA_UNIT, ADC_DMA_CH, &stcAdcDmaInit))
    {
        for (;;)
        {
        }
    }

    (void)DMA_RepeatStructInit(&stcDmaRepeatInit);
    stcDmaRepeatInit.u32Mode = DMA_RPT_SRC;
    stcDmaRepeatInit.u32SrcCount = 3UL;
    stcDmaRepeatInit.u32DestCount = 0UL;
    (void)DMA_RepeatInit(ADC_DMA_UNIT, ADC_DMA_CH, &stcDmaRepeatInit);

    AOS_SetTriggerEventSrc(ADC_DMA_TRIG_CH, ADC_DMA_TRIG_SRC);
    DMA_ClearTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0);

    {
        stc_irq_signin_config_t stcIrqCfg;
        int32_t i32IrqRet;
        stcIrqCfg.enIntSrc = ADC_DMA_TC_INT_SRC;
        stcIrqCfg.enIRQn = ADC_DMA_TC_IRQn;
        stcIrqCfg.pfnCallback = &ADC_DMA_TC_IrqCallback;
        i32IrqRet = INTC_IrqSignIn(&stcIrqCfg);
        if (LL_OK != i32IrqRet)
        {
            DDL_Printf("DMA IRQ SignIn FAIL: %d\r\n", (int)i32IrqRet);
        }
        NVIC_ClearPendingIRQ(stcIrqCfg.enIRQn);
        NVIC_SetPriority(stcIrqCfg.enIRQn, DDL_IRQ_PRIO_DEFAULT);
        NVIC_EnableIRQ(stcIrqCfg.enIRQn);
    }

    DMA_Cmd(ADC_DMA_UNIT, ENABLE);
}

int32_t ADC_StartConversion(void)
{
    return LL_OK;
}

int32_t ADC_DMA_Start(uint16_t *pu16Dest, uint16_t u16SampleCount)
{
    int32_t i32Ret = LL_ERR_INVD_PARAM;
    uint16_t u16BlockSize = 3U;
    uint16_t u16TransCount = u16SampleCount / 3U;

    if ((NULL != pu16Dest) && (u16SampleCount > 0U) && (0U == (((uint32_t)pu16Dest) & 0x1UL)))
    {
        m_pu16DmaDest = pu16Dest;
        m_u8DmaTcFlag = 0U;
        m_u8TcHwWarned = 0U;

        (void)DMA_ChCmd(ADC_DMA_UNIT, ADC_DMA_CH, DISABLE);
        DMA_ClearTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0);

        (void)DMA_SetSrcAddr(ADC_DMA_UNIT, ADC_DMA_CH, (uint32_t)(&ADC_UNIT->DR1));
        (void)DMA_SetDestAddr(ADC_DMA_UNIT, ADC_DMA_CH, (uint32_t)m_pu16DmaDest);
        (void)DMA_SetBlockSize(ADC_DMA_UNIT, ADC_DMA_CH, u16BlockSize);
        (void)DMA_SetTransCount(ADC_DMA_UNIT, ADC_DMA_CH, u16TransCount);
        (void)DMA_SetSrcRepeatSize(ADC_DMA_UNIT, ADC_DMA_CH, (uint32_t)u16BlockSize);
        (void)DMA_ChCmd(ADC_DMA_UNIT, ADC_DMA_CH, ENABLE);

        i32Ret = LL_OK;
    }

    return i32Ret;
}

static void ADC_DMA_TC_IrqCallback(void)
{
    DMA_ClearTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0);
    m_u8DmaTcFlag = 1U;
}

en_flag_status_t ADC_DMA_IsTransferComplete(void)
{
    if (0U != m_u8DmaTcFlag)
    {
        return SET;
    }
    if (SET == DMA_GetTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0))
    {
        if (0U == m_u8TcHwWarned)
        {
            m_u8TcHwWarned = 1U;
        }
        return SET;
    }
    return RESET;
}

void ADC_DMA_ClearTransferCompleteFlag(void)
{
    m_u8DmaTcFlag = 0U;
    DMA_ClearTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0);
}
#endif
