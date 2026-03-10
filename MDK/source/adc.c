#include "adc.h"
#include "main.h"

/* SDIO transfer mode */
#define ADC_TRANS_BLOCK_MD_POLLING (0U)
#define ADC_TRANS_BLOCK_MD_INT (1U)
#define ADC_TRANS_BLOCK_MD_DMA (2U)
/* Populate the following macro with an value, reference "ADC transfer mode" */
#define ADC_TRANS_BLOCK_MD (ADC_TRANS_BLOCK_MD_DMA)

/* ADC pin definition */
#define ADC_PORT (GPIO_PORT_C)
#define ADC_PIN (GPIO_PIN_00)
#define ADC_PIN1 (GPIO_PIN_01)
#define ADC_PIN2 (GPIO_PIN_02)
#define ADC_PIN3 (GPIO_PIN_03)
#define ADC_PIN4 (GPIO_PIN_04)
#define ADC_PIN5 (GPIO_PIN_05)
#define ADC_PIN6 (GPIO_PIN_06)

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
#define ADC_CH_START (ADC_CH10)
#define ADC_MX_CH (ADC_MX_CH10 | ADC_MX_CH11 | ADC_MX_CH12 | ADC_MX_CH13 | ADC_MX_CH14 | ADC_MX_CH15)

/* ADC trigger event source */
#define ADC_TRIG_SEL (AOS_ADC1_0)
#define ADC_EVT_SRC (EVT_SRC_TMR4_1_SCMP0)

static uint16_t *m_pu16DmaDest = NULL;
static uint16_t m_u16DmaSampleCount = 0U;
static volatile uint8_t m_u8DmaTcFlag = 0U; /* DMA 传输完成中断标志 */
static uint8_t m_u8TcHwWarned = 0U;         /* 仅打印一次硬件TC回退提示 */
static void ADC_DMA_TC_IrqCallback(void);

/**
 * @brief  Initializes ADC.
 * @param  None
 * @retval None
 */
void ADC_Config(void)
{
    stc_adc_init_t stcAdcInit;
    stc_gpio_init_t stcGpioInit;

    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_ANALOG;
    (void)GPIO_Init(ADC_PORT, ADC_PIN, &stcGpioInit);
    (void)GPIO_Init(ADC_PORT, ADC_PIN1, &stcGpioInit);
    (void)GPIO_Init(ADC_PORT, ADC_PIN2, &stcGpioInit);
    (void)GPIO_Init(ADC_PORT, ADC_PIN3, &stcGpioInit);
    (void)GPIO_Init(ADC_PORT, ADC_PIN4, &stcGpioInit);
    (void)GPIO_Init(ADC_PORT, ADC_PIN5, &stcGpioInit);
    (void)GPIO_Init(ADC_PORT, ADC_PIN6, &stcGpioInit);

    /* Enable ADC peripheral clock */
    ADC_FCG_ENABLE();

    /* Initializes ADC. */
    (void)ADC_StructInit(&stcAdcInit);
    (void)ADC_Init(ADC_UNIT, &stcAdcInit);

    /* Enable AOS peripheral clock */
    FCG_Fcg0PeriphClockCmd(FCG0_PERIPH_AOS, ENABLE);

    /* Specifies the hard trigger for the specified ADC sequence. */
    ADC_TriggerConfig(ADC_UNIT, ADC_SEQ_A, ADC_HARDTRIG_EVT0);

    /* Specifies the trigger event. */
    AOS_SetTriggerEventSrc(ADC_TRIG_SEL, ADC_EVT_SRC);

    /* Enable the sequence A trigger function of ADC. */
    ADC_TriggerCmd(ADC_UNIT, ADC_SEQ_A, ENABLE);

    /* Enable ADC multi-channel sequence A: CH10~CH15 (PC0~PC5). */
    ADC_MxChCmd(ADC_UNIT, ADC_SEQ_A, ADC_MX_CH, ENABLE);
}

#if (ADC_TRANS_BLOCK_MD == ADC_TRANS_BLOCK_MD_DMA)
void ADC_DMA_Config(void)
{
    stc_dma_init_t stcAdcDmaInit;
    stc_dma_repeat_init_t stcDmaRepeatInit;

    FCG_Fcg0PeriphClockCmd(ADC_DMA_CLK, ENABLE);
    (void)DMA_StructInit(&stcAdcDmaInit);
    stcAdcDmaInit.u32IntEn = DMA_INT_DISABLE; /* IE=1会导致DMA不完成，保持关闭 */
    stcAdcDmaInit.u32DataWidth = DMA_DATAWIDTH_16BIT;
    stcAdcDmaInit.u32SrcAddrInc = DMA_SRC_ADDR_INC;
    stcAdcDmaInit.u32DestAddrInc = DMA_DEST_ADDR_INC;
    stcAdcDmaInit.u32SrcAddr = (uint32_t)(&ADC_UNIT->DR10);
    stcAdcDmaInit.u32DestAddr = 0UL;
    stcAdcDmaInit.u32BlockSize = 6U; /* 6 个 ADC 通道 */
    stcAdcDmaInit.u32TransCount = 0U;
    if (LL_OK != DMA_Init(ADC_DMA_UNIT, ADC_DMA_CH, &stcAdcDmaInit))
    {
        for (;;)
        {
        }
    }

    /* 启用源地址重复模式：每搬完 6 个数据后源地址重置回 DR10，
       这样每次 ADC EOCA 触发都能正确读取 DR10~DR15 */
    (void)DMA_RepeatStructInit(&stcDmaRepeatInit);
    stcDmaRepeatInit.u32Mode = DMA_RPT_SRC;
    stcDmaRepeatInit.u32SrcCount = 6UL; /* 源地址每 6 个数据重复 */
    stcDmaRepeatInit.u32DestCount = 0UL;
    (void)DMA_RepeatInit(ADC_DMA_UNIT, ADC_DMA_CH, &stcDmaRepeatInit);

    AOS_SetTriggerEventSrc(ADC_DMA_TRIG_CH, ADC_DMA_TRIG_SRC);
    DMA_ClearTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0);

    /* 注册 DMA2 CH0 TC 中断到专用 IRQ (与 USART/SD 相同的方式) */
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
        else
        {
            DDL_Printf("DMA IRQ OK, CHCTL=0x%08lX, MASK1=0x%08lX\r\n",
                       ADC_DMA_UNIT->CHCTL0, ADC_DMA_UNIT->INTMASK1);
        }
        NVIC_ClearPendingIRQ(stcIrqCfg.enIRQn);
        NVIC_SetPriority(stcIrqCfg.enIRQn, DDL_IRQ_PRIO_DEFAULT);
        NVIC_EnableIRQ(stcIrqCfg.enIRQn);
    }

    DMA_Cmd(ADC_DMA_UNIT, ENABLE);
}

int32_t ADC_StartConversion(void)
{
    return ADC_Start(ADC_UNIT);
}

int32_t ADC_DMA_Start(uint16_t *pu16Dest, uint16_t u16SampleCount)
{
    int32_t i32Ret = LL_ERR_INVD_PARAM;
    /* ADC 使用 6 个通道 (CH10~CH15)，每次 EOCA 触发搬运 6 个 16-bit 数据。
       DMA block size 寄存器最大 1024，不能直接传入总采样数。
       拆分为：blockSize = 6 (每次触发搬运的数据个数)
               transCount = u16SampleCount / 6 (触发次数) */
    uint16_t u16BlockSize = 6U; /* 每次 ADC 转换完搬运 6 个通道数据 */
    uint16_t u16TransCount = u16SampleCount / u16BlockSize;

    if ((NULL != pu16Dest) && (u16SampleCount > 0U) && (0U == (((uint32_t)pu16Dest) & 0x1UL)) &&
        (0U == (u16SampleCount % u16BlockSize)))
    {
        m_pu16DmaDest = pu16Dest;
        m_u16DmaSampleCount = u16SampleCount;
        m_u8DmaTcFlag = 0U; /* 清除中断标志 */
        m_u8TcHwWarned = 0U;

        (void)DMA_ChCmd(ADC_DMA_UNIT, ADC_DMA_CH, DISABLE);
        DMA_ClearTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0);

        (void)DMA_SetSrcAddr(ADC_DMA_UNIT, ADC_DMA_CH, (uint32_t)(&ADC_UNIT->DR10));
        (void)DMA_SetDestAddr(ADC_DMA_UNIT, ADC_DMA_CH, (uint32_t)m_pu16DmaDest);
        (void)DMA_SetBlockSize(ADC_DMA_UNIT, ADC_DMA_CH, u16BlockSize);
        (void)DMA_SetTransCount(ADC_DMA_UNIT, ADC_DMA_CH, u16TransCount);
        (void)DMA_SetSrcRepeatSize(ADC_DMA_UNIT, ADC_DMA_CH, (uint32_t)u16BlockSize);
        (void)DMA_ChCmd(ADC_DMA_UNIT, ADC_DMA_CH, ENABLE);

        i32Ret = LL_OK;
    }

    return i32Ret;
}

/**
 * @brief  DMA2 CH0 传输完成中断回调函数 (专用 IRQ)
 */
static void ADC_DMA_TC_IrqCallback(void)
{
    DMA_ClearTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0);
    m_u8DmaTcFlag = 1U;
}

en_flag_status_t ADC_DMA_IsTransferComplete(void)
{
    /* 优先检查中断标志 */
    if (0U != m_u8DmaTcFlag)
    {
        return SET;
    }
    /* 备用：检查硬件标志位 (诊断用，证明DMA传输是否完成但中断未触发) */
    if (SET == DMA_GetTransCompleteStatus(ADC_DMA_UNIT, DMA_FLAG_TC_CH0))
    {
        if (0U == m_u8TcHwWarned)
        {
            // DDL_Printf("ADC DMA TC by HW flag (IRQ not hit)\r\n");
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
