#include "CH346.h"
#include "hc32_ll_gpio.h"
#include "hc32_ll_utility.h"
#include "main.h"
#include "stdlib.h"
#include "string.h"
#include "usart.h"

static volatile uint8_t m_u8ParaDmaDone = 1U;

__attribute__((aligned(4))) slv_para_buf_t para_t[CH346_BLKNUM];
uint32_t load, deal;
uint8_t RD0_WR1;

static void Para_Host_Delay(void)
{
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    __NOP();
}

static void Para_Host_WaitWriteReady(void)
{
    while (WRNF_IS_HI())
    {
    }
}

static void Para_Host_WriteByteReady(uint8_t data)
{
#if (FIFO_PER_BYTE_WRNF_CHECK != 0U)
    Para_Host_WaitWriteReady();
#endif
    Para_FastWrite_Byte(data);
}

void Para_GPIO_Init(void)
{
    stc_gpio_init_t stcGpioInit;
    (void)GPIO_StructInit(&stcGpioInit);

    GPIO_REG_Unlock();

    /* 解除模拟功能: PC0~PC7 (数据总线), PE8~PE14 (控制总线) */
    GPIO_AnalogCmd(GPIO_PORT_C, PC_DATA_PINS, DISABLE);
    GPIO_AnalogCmd(GPIO_PORT_E,
                   CH346_CS_PIN | CH346_RD_PIN | CH346_WR_PIN | CH346_A0_PIN |
                   CH346_RDNE_PIN | CH346_WRNF_PIN | CH346_LED_PIN,
                   DISABLE);

    /* 设置为 GPIO 功能 */
    GPIO_SetFunc(GPIO_PORT_C, PC_DATA_PINS, GPIO_FUNC_0);
    GPIO_SetFunc(GPIO_PORT_E,
                 CH346_CS_PIN | CH346_RD_PIN | CH346_WR_PIN | CH346_A0_PIN |
                 CH346_RDNE_PIN | CH346_WRNF_PIN | CH346_LED_PIN,
                 GPIO_FUNC_0);

    /* Output pins: use medium drive to reduce parallel-bus edge noise during
     * live FIFO streaming while still keeping enough timing margin. */
    stcGpioInit.u16PinState = PIN_STAT_SET;
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinOutputType = PIN_OUT_TYPE_CMOS;
    stcGpioInit.u16PinDrv = PIN_MID_DRV;
    stcGpioInit.u16Latch = PIN_LATCH_OFF;
    stcGpioInit.u16PullUp = PIN_PU_OFF;
    stcGpioInit.u16Invert = PIN_INVT_OFF;
    stcGpioInit.u16ExtInt = PIN_EXTINT_OFF;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_E,
                    CH346_CS_PIN | CH346_RD_PIN | CH346_WR_PIN | CH346_A0_PIN | CH346_LED_PIN,
                    &stcGpioInit);
    (void)GPIO_Init(GPIO_PORT_C, PC_DATA_PINS, &stcGpioInit);

    /* Input pins: medium drive is sufficient here as well. */
    stcGpioInit.u16PinState = PIN_STAT_SET;
    stcGpioInit.u16PinDir = PIN_DIR_IN;
    stcGpioInit.u16PinOutputType = PIN_OUT_TYPE_CMOS;
    stcGpioInit.u16PinDrv = PIN_MID_DRV;
    stcGpioInit.u16Latch = PIN_LATCH_OFF;
    stcGpioInit.u16PullUp = PIN_PU_OFF;
    stcGpioInit.u16Invert = PIN_INVT_OFF;
    stcGpioInit.u16ExtInt = PIN_EXTINT_OFF;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_E, CH346_RDNE_PIN | CH346_WRNF_PIN, &stcGpioInit);

    LED_HI();
    GPIO_REG_Lock();
}

void Para_DMA_Init(void)
{
    /* 确保 PE10(WR) 为 GPIO 模式并输出高电平 */
    GPIO_REG_Unlock();
    GPIO_AnalogCmd(CH346_CTRL_PORT, CH346_WR_PIN, DISABLE);
    GPIO_SetFunc(CH346_CTRL_PORT, CH346_WR_PIN, GPIO_FUNC_0);
    GPIO_REG_Lock();

    WR_HIGH();
}

void Para_DMA_WriteBurst(const uint8_t *pu8Data, uint32_t u32Len)
{
    uint32_t i;

    if ((NULL == pu8Data) || (0U == u32Len))
    {
        return;
    }

    for (i = 0U; i < u32Len; i++)
    {
        Para_Host_WriteByteReady(pu8Data[i]);
    }

    m_u8ParaDmaDone = 1U;
}

uint8_t Para_DMA_IsDone(void)
{
    return 1U;
}

void Para_DMA_WaitDone(void)
{
}

void Para_DMA_Stop(void)
{
    WR_HIGH();
    m_u8ParaDmaDone = 1U;
}

void Para_Host_WriteBulkCPU(const uint8_t *pu8Data, uint32_t u32Len)
{
    uint32_t i;

    if ((NULL == pu8Data) || (0U == u32Len))
    {
        return;
    }

    DATA_BUS_SET_OUTPUT();

    i = 0U;
    while (i + 4U <= u32Len)
    {
#if (FIFO_PER_BYTE_WRNF_CHECK != 0U)
        Para_Host_WriteByteReady(pu8Data[i]);
        Para_Host_WriteByteReady(pu8Data[i + 1U]);
        Para_Host_WriteByteReady(pu8Data[i + 2U]);
        Para_Host_WriteByteReady(pu8Data[i + 3U]);
#else
        Para_FastWrite_4Bytes(pu8Data[i], pu8Data[i + 1U], pu8Data[i + 2U], pu8Data[i + 3U]);
#endif
        i += 4U;
    }
    while (i < u32Len)
    {
        Para_Host_WriteByteReady(pu8Data[i]);
        i++;
    }
}

void Para_Host_WriteSDFrame(const uint8_t *pu8FrameData, uint32_t u32FrameLen)
{
    uint32_t u32Offset = 0U;
    uint32_t u32ChunkLen;
    uint16_t ofs;
    uint8_t *p;
    uint8_t au8Header[4];

    DATA_BUS_SET_OUTPUT();

    while (u32Offset < u32FrameLen)
    {
        u32ChunkLen = u32FrameLen - u32Offset;
        if (u32ChunkLen > 512U)
        {
            u32ChunkLen = 512U;
        }

        Para_Host_WaitWriteReady();

        para_t[deal & CH346_BLKMASK].len = u32ChunkLen;

        p = (uint8_t *)&(para_t[deal & CH346_BLKMASK].len);
        ofs = (uint16_t)((uint32_t)p - (uint32_t)(uint8_t *)para_t);

        Para_Host_Write_CMD(DEF_CMD_SLV_PARA_WR);

        Para_Host_WriteByteReady((uint8_t)ofs);
        Para_Host_WriteByteReady((uint8_t)(ofs >> 8));
        Para_Host_WriteByteReady((uint8_t)(u32ChunkLen + 4U));
        Para_Host_WriteByteReady((uint8_t)((u32ChunkLen + 4U) >> 8));

        //Para_Host_Delay();

        au8Header[0] = (uint8_t)(u32ChunkLen & 0xFFU);
        au8Header[1] = (uint8_t)((u32ChunkLen >> 8) & 0xFFU);
        au8Header[2] = (uint8_t)((u32ChunkLen >> 16) & 0xFFU);
        au8Header[3] = (uint8_t)((u32ChunkLen >> 24) & 0xFFU);

        Para_Host_WriteByteReady(au8Header[0]);
        Para_Host_WriteByteReady(au8Header[1]);
        Para_Host_WriteByteReady(au8Header[2]);
        Para_Host_WriteByteReady(au8Header[3]);

        Para_Host_WriteBulkCPU(&pu8FrameData[u32Offset], u32ChunkLen);

        CS_HIGH_FAST();
        deal++;
        u32Offset += u32ChunkLen;
    }
}

void Para_Host_Write_CMD(uint8_t cmd)
{
    DATA_BUS_SET_OUTPUT();
#if (FIFO_PER_BYTE_WRNF_CHECK != 0U)
    Para_Host_WaitWriteReady();
#endif
    DATA_BUS_WRITE(cmd);
    A0_HIGH_FAST();
    CS_LOW_FAST();

    //Para_Host_Delay();
    //Para_Host_Delay();

    WR_LOW_FAST();
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    __NOP();
//    __NOP();
//    __NOP();
//    __NOP();
//    __NOP();
    //__NOP();
    //__NOP();
    //__NOP();
    WR_HIGH_FAST();
//    __NOP();
//    __NOP();
    A0_LOW_FAST();
}

void Para_Host_Write_Data(uint8_t data)
{
#if (FIFO_PER_BYTE_WRNF_CHECK != 0U)
    Para_Host_WaitWriteReady();
#endif
    DATA_BUS_WRITE(data);
    __NOP();
    __NOP();
    WR_LOW_FAST();
    __NOP();
    WR_HIGH_FAST();
    __NOP();
    __NOP();
}

void Para_Host_ResetOfs(void)
{
    uint8_t retry;
    uint8_t temp8;

    retry = 0U;
    do
    {
        Para_Host_Write_CMD(DEF_CMD_SLV_PARA_RD);
        Para_Host_Write_Data(0x00);
        Para_Host_Write_Data(0x00);
        Para_Host_Write_Data(0x01);
        Para_Host_Write_Data(0x00);

        Para_Host_Delay();
        DATA_BUS_SET_INPUT();

        RD_LOW_FAST();
        __NOP();
        __NOP();
        __NOP();
        __NOP();
        __NOP();
        RD_HIGH_FAST();
        __NOP();
        __NOP();
        __NOP();
        __NOP();
        __NOP();
        temp8 = DATA_BUS_READ();

        CS_HIGH_FAST();

        printf("%d : %d\n", retry, temp8);
        if ((retry > 0U) && (temp8 == 0U))
        {
            break;
        }

        DDL_DelayMS(10);
        retry++;
    } while (retry < RESET_RETRY_MAX);

    if (retry >= RESET_RETRY_MAX)
    {
        while (1)
        {
        }
    }

    printf("CH346 Reset OK\r\n");
}

void Para_Host_Read(void)
{
    uint32_t i;
    uint8_t *p;
    uint16_t ofs;
    uint16_t len;

    p = (uint8_t *)&(para_t[load & CH346_BLKMASK].len);
    ofs = (uint16_t)((uint32_t)p - (uint32_t)(uint8_t *)para_t);
    len = 512U;

    Para_Host_Write_CMD(DEF_CMD_SLV_PARA_RD);
    Para_Host_Write_Data((uint8_t)ofs);
    Para_Host_Write_Data((uint8_t)(ofs >> 8));
    Para_Host_Write_Data((uint8_t)(len + 4U));
    Para_Host_Write_Data((uint8_t)((len + 4U) >> 8));

    Para_Host_Delay();
    DATA_BUS_SET_INPUT();

    i = 0U;
    while (i < 516U)
    {
        RD_LOW_FAST();
        FIFO_FAST_RD_LOW_NOP();
        RD_HIGH_FAST();
        p[i] = DATA_BUS_READ();
        FIFO_FAST_RD_HOLD_NOP();
        i++;
    }

    CS_HIGH_FAST();
}

void Para_Host_Write(void)
{
    uint32_t i;
    uint8_t *p;
    uint16_t ofs;
    uint16_t len;

    p = (uint8_t *)&(para_t[deal & CH346_BLKMASK].len);
    ofs = (uint16_t)((uint32_t)p - (uint32_t)(uint8_t *)para_t);
    len = (uint16_t)para_t[deal & CH346_BLKMASK].len;

    Para_Host_Write_CMD(DEF_CMD_SLV_PARA_WR);
    Para_Host_Write_Data((uint8_t)ofs);
    Para_Host_Write_Data((uint8_t)(ofs >> 8));
    Para_Host_Write_Data((uint8_t)(len + 4U));
    Para_Host_Write_Data((uint8_t)((len + 4U) >> 8));

    Para_Host_Delay();

    i = 0U;
    while (i < (len + 4U))
    {
        Para_Host_WriteByteReady(p[i]);
        i++;
    }

    CS_HIGH_FAST();
}
