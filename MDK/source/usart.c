#include "usart.h"
#include "main.h"
#include "stdio.h"
#include "stdlib.h"
#include "string.h"

/*******************************************************************************
 * Local pre-processor symbols/macros ('#define')
 ******************************************************************************/
/* USART TX/RX Port/Pin definition */
#define USART_TX_Port GPIO_PORT_A
#define USART_TX_Pin GPIO_PIN_04
#define USART_TX_Func GPIO_FUNC_32

#define USART_RX_Port GPIO_PORT_A
#define USART_RX_Pin GPIO_PIN_06
#define USART_RX_Func GPIO_FUNC_33

/* USART unit definition */
#define USART_UNIT (CM_USART1)
#define USART_FCG_ENABLE() (FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_USART1, ENABLE))

/* USART interrupt definition */
#define USART_RX_ERR_IRQn (INT000_IRQn)
#define USART_RX_ERR_INT_SRC (INT_SRC_USART1_EI)

#define USART_RX_FULL_IRQn (INT001_IRQn)
#define USART_RX_FULL_INT_SRC (INT_SRC_USART1_RI)

#define USART_TX_EMPTY_IRQn (INT002_IRQn)
#define USART_TX_EMPTY_INT_SRC (INT_SRC_USART1_TI)

#define USART_TX_CPLT_IRQn (INT003_IRQn)
#define USART_TX_CPLT_INT_SRC (INT_SRC_USART1_TCI)

/*******************************************************************************
 * 命令接收状态机
 ******************************************************************************/
#define RX_BUF_SIZE (8U)

static volatile uint8_t m_au8RxBuf[RX_BUF_SIZE];
static volatile uint8_t m_u8RxIdx = 0U;
static volatile uint8_t m_u8CmdReady = 0U;
static volatile uint8_t m_u8CmdType = USART_CMD_NONE;
static volatile uint32_t m_u32ReadFrameCount = 0UL;

/*******************************************************************************
 * Local function prototypes ('static')
 ******************************************************************************/
static void USART_RxError_IrqCallback(void);
static void USART_RxFull_IrqCallback(void);
static void USART_TxEmpty_IrqCallback(void);
static void USART_TxComplete_IrqCallback(void);
static int32_t USART_PrintfPreinit(void *vpDevice, uint32_t u32Baudrate);
static void INTC_IrqInstalHandler(const stc_irq_signin_config_t *pstcConfig, uint32_t u32Priority);

/*******************************************************************************
 * Function implementation
 ******************************************************************************/
void USART_Init(void)
{
    stc_usart_uart_init_t stcUsartInit;
    stc_irq_signin_config_t stcIrqSigninConfig;

    /* Configure USART RX/TX pin. */
    GPIO_SetFunc(USART_RX_Port, USART_RX_Pin, USART_RX_Func);
    GPIO_SetFunc(USART_TX_Port, USART_TX_Pin, USART_TX_Func);

    /* Enable peripheral clock */
    USART_FCG_ENABLE();

    /* Initialize UART. */
    (void)USART_UART_StructInit(&stcUsartInit);
    stcUsartInit.u32ClockDiv = USART_CLK_DIV64;
    stcUsartInit.u32Baudrate = 115200UL;
    stcUsartInit.u32OverSampleBit = USART_OVER_SAMPLE_8BIT;
    (void)USART_UART_Init(USART_UNIT, &stcUsartInit, NULL);
    USART_FuncCmd(USART_UNIT, (USART_RX | USART_TX), ENABLE);
    DDL_PrintfInit(USART_UNIT, stcUsartInit.u32Baudrate, USART_PrintfPreinit);

    /* Register RX error IRQ handler && configure NVIC. */
    stcIrqSigninConfig.enIRQn = USART_RX_ERR_IRQn;
    stcIrqSigninConfig.enIntSrc = USART_RX_ERR_INT_SRC;
    stcIrqSigninConfig.pfnCallback = &USART_RxError_IrqCallback;
    INTC_IrqInstalHandler(&stcIrqSigninConfig, DDL_IRQ_PRIO_DEFAULT);

    /* Register RX full IRQ handler && configure NVIC. */
    stcIrqSigninConfig.enIRQn = USART_RX_FULL_IRQn;
    stcIrqSigninConfig.enIntSrc = USART_RX_FULL_INT_SRC;
    stcIrqSigninConfig.pfnCallback = &USART_RxFull_IrqCallback;
    INTC_IrqInstalHandler(&stcIrqSigninConfig, DDL_IRQ_PRIO_DEFAULT);

    /* Register TX empty IRQ handler && configure NVIC. */
    stcIrqSigninConfig.enIRQn = USART_TX_EMPTY_IRQn;
    stcIrqSigninConfig.enIntSrc = USART_TX_EMPTY_INT_SRC;
    stcIrqSigninConfig.pfnCallback = &USART_TxEmpty_IrqCallback;
    INTC_IrqInstalHandler(&stcIrqSigninConfig, DDL_IRQ_PRIO_DEFAULT);

    /* Register TX complete IRQ handler && configure NVIC. */
    stcIrqSigninConfig.enIRQn = USART_TX_CPLT_IRQn;
    stcIrqSigninConfig.enIntSrc = USART_TX_CPLT_INT_SRC;
    stcIrqSigninConfig.pfnCallback = &USART_TxComplete_IrqCallback;
    INTC_IrqInstalHandler(&stcIrqSigninConfig, DDL_IRQ_PRIO_DEFAULT);
}

/**
 * @brief  启用USART RX中断 (开始接收命令)
 */
void USART_EnableRxInt(void)
{
    m_u8RxIdx = 0U;
    m_u8CmdReady = 0U;
    m_u8CmdType = USART_CMD_NONE;
    USART_FuncCmd(USART_UNIT, USART_INT_RX, ENABLE);
}

/**
 * @brief  检查是否收到完整命令
 * @retval 1=已收到, 0=未收到
 */
uint8_t USART_HasCommand(void)
{
    return m_u8CmdReady;
}

/**
 * @brief  获取命令类型
 * @retval USART_CMD_NONE / USART_CMD_READOUT / USART_CMD_RECORD
 */
uint8_t USART_GetCommand(void)
{
    return m_u8CmdType;
}

/**
 * @brief  获取上位机指定的读取帧数
 * @retval 帧数
 */
uint32_t USART_GetReadFrameCount(void)
{
    return m_u32ReadFrameCount;
}

/**
 * @brief  USART RX IRQ callback
 *         命令协议:
 *           "RD" + 4字节帧数(little-endian) = 读取模式 (共6字节)
 *           "RC"                            = 记录模式 (共2字节)
 */
static void USART_RxFull_IrqCallback(void)
{
    uint8_t u8Data;

    if (SET == USART_GetStatus(USART_UNIT, USART_FLAG_RX_FULL))
    {
        u8Data = (uint8_t)USART_ReadData(USART_UNIT);

        if (m_u8CmdReady != 0U)
        {
            return; /* 已有命令等待处理 */
        }

        if (m_u8RxIdx < RX_BUF_SIZE)
        {
            m_au8RxBuf[m_u8RxIdx] = u8Data;
            m_u8RxIdx++;
        }

        /* 检查 "RC" (2字节) */
        if ((m_u8RxIdx >= 2U) &&
            (m_au8RxBuf[0] == 'R') && (m_au8RxBuf[1] == 'C'))
        {
            m_u8CmdType = USART_CMD_RECORD;
            m_u8CmdReady = 1U;
            USART_FuncCmd(USART_UNIT, USART_INT_RX, DISABLE);
            return;
        }

        /* 检查 "RD" + 4字节帧数 (共6字节) */
        if ((m_u8RxIdx >= 6U) &&
            (m_au8RxBuf[0] == 'R') && (m_au8RxBuf[1] == 'D'))
        {
            m_u32ReadFrameCount = (uint32_t)m_au8RxBuf[2] |
                                  ((uint32_t)m_au8RxBuf[3] << 8U) |
                                  ((uint32_t)m_au8RxBuf[4] << 16U) |
                                  ((uint32_t)m_au8RxBuf[5] << 24U);
            m_u8CmdType = USART_CMD_READOUT;
            m_u8CmdReady = 1U;
            USART_FuncCmd(USART_UNIT, USART_INT_RX, DISABLE);
            return;
        }

        /* 超过6字节还没匹配 → 重置 */
        if (m_u8RxIdx >= RX_BUF_SIZE)
        {
            m_u8RxIdx = 0U;
        }
    }
}

static void USART_TxEmpty_IrqCallback(void)
{
}

static void USART_TxComplete_IrqCallback(void)
{
}

static void USART_RxError_IrqCallback(void)
{
    if (SET == USART_GetStatus(USART_UNIT, (USART_FLAG_PARITY_ERR | USART_FLAG_FRAME_ERR | USART_FLAG_OVERRUN)))
    {
        (void)USART_ReadData(USART_UNIT);
        USART_ClearStatus(USART_UNIT, (USART_FLAG_PARITY_ERR | USART_FLAG_FRAME_ERR | USART_FLAG_OVERRUN));
    }
}

static void INTC_IrqInstalHandler(const stc_irq_signin_config_t *pstcConfig, uint32_t u32Priority)
{
    if (NULL != pstcConfig)
    {
        (void)INTC_IrqSignIn(pstcConfig);
        NVIC_ClearPendingIRQ(pstcConfig->enIRQn);
        NVIC_SetPriority(pstcConfig->enIRQn, u32Priority);
        NVIC_EnableIRQ(pstcConfig->enIRQn);
    }
}

static int32_t USART_PrintfPreinit(void *vpDevice, uint32_t u32Baudrate)
{
    (void)vpDevice;
    (void)u32Baudrate;
    return LL_OK;
}
