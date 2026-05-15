#ifndef CH346_H
#define CH346_H

#include "main.h"
#include "hc32_ll_gpio.h"
#include "hc32_ll_tmra.h"
#include "hc32_ll_dma.h"
#include "hc32_ll_aos.h"

#define HOST_RD_TYPE                1
#define BLOCK_NUM                   1

#define CH346_BLKNUM                16
#define CH346_BLKMASK               (CH346_BLKNUM - 1)
#define GET_REMAIN()                (load - deal)
#define GET_FREE()                  (BLOCK_NUM - GET_REMAIN())

#define DEF_CMD_SLV_PARA_WR         0xAA
#define DEF_CMD_SLV_PARA_RD         0xBB

#define RESET_RETRY_MAX             100

typedef struct {
    uint32_t len;
    uint8_t buf[512];
} slv_para_buf_t;

extern slv_para_buf_t para_t[CH346_BLKNUM];
extern uint32_t load, deal;
extern uint8_t RD0_WR1;

/*
 * CH346 pin map (与参考工程 HC32V1.0 保持一致)
 * PC0~PC7  -> DATA0~DATA7
 * PE8      -> CS
 * PE9      -> RD
 * PE10     -> WR
 * PE11     -> A0
 * PE12     -> RDNE
 * PE13     -> WRNF
 * PE14     -> LED
 */
#define CH346_CTRL_PORT             GPIO_PORT_E
#define CH346_DATA_PORT             GPIO_PORT_C

#define CH346_CS_PIN                GPIO_PIN_08
#define CH346_RD_PIN                GPIO_PIN_09
#define CH346_WR_PIN                GPIO_PIN_10
#define CH346_A0_PIN                GPIO_PIN_11
#define CH346_RDNE_PIN              GPIO_PIN_12
#define CH346_WRNF_PIN              GPIO_PIN_13
#define CH346_LED_PIN               GPIO_PIN_14

#define CS_HIGH()                   GPIO_SetPins(CH346_CTRL_PORT, CH346_CS_PIN)
#define CS_LOW()                    GPIO_ResetPins(CH346_CTRL_PORT, CH346_CS_PIN)
#define RD_HIGH()                   GPIO_SetPins(CH346_CTRL_PORT, CH346_RD_PIN)
#define RD_LOW()                    GPIO_ResetPins(CH346_CTRL_PORT, CH346_RD_PIN)
#define WR_HIGH()                   GPIO_SetPins(CH346_CTRL_PORT, CH346_WR_PIN)
#define WR_LOW()                    GPIO_ResetPins(CH346_CTRL_PORT, CH346_WR_PIN)
#define A0_HIGH()                   GPIO_SetPins(CH346_CTRL_PORT, CH346_A0_PIN)
#define A0_LOW()                    GPIO_ResetPins(CH346_CTRL_PORT, CH346_A0_PIN)
#define RDNE_IS_LO()                (GPIO_ReadInputPins(CH346_CTRL_PORT, CH346_RDNE_PIN) == PIN_RESET)
#define WRNF_IS_LO()                (GPIO_ReadInputPins(CH346_CTRL_PORT, CH346_WRNF_PIN) == PIN_RESET)
#define RDNE_IS_HI()                (GPIO_ReadInputPins(CH346_CTRL_PORT, CH346_RDNE_PIN) == PIN_SET)
#define WRNF_IS_HI()                (GPIO_ReadInputPins(CH346_CTRL_PORT, CH346_WRNF_PIN) == PIN_SET)
#define LED_HI()                    GPIO_SetPins(CH346_CTRL_PORT, CH346_LED_PIN)
#define LED_LO()                    GPIO_ResetPins(CH346_CTRL_PORT, CH346_LED_PIN)

/* 数据总线: PC0~PC7 */
#define PC_DATA_PINS                (GPIO_PIN_00 | GPIO_PIN_01 | GPIO_PIN_02 | GPIO_PIN_03 | \
                                     GPIO_PIN_04 | GPIO_PIN_05 | GPIO_PIN_06 | GPIO_PIN_07)
#define PC_DATA_MASK                (0x00FFU)

#define FIFO_FAST_WR_NOP_ENABLE     (1U)
#define FIFO_PER_BYTE_WRNF_CHECK    (0U)
#if (FIFO_FAST_WR_NOP_ENABLE != 0U)
#define FIFO_FAST_WR_SETUP_NOP()    do { __NOP(); __NOP(); } while (0)
#define FIFO_FAST_WR_LOW_NOP()      do { __NOP(); __NOP(); __NOP(); __NOP(); } while (0)
#define FIFO_FAST_WR_HOLD_NOP()     do { __NOP(); __NOP(); } while (0)
#define FIFO_FAST_RD_LOW_NOP()      do { __NOP(); __NOP(); } while (0)
#define FIFO_FAST_RD_HOLD_NOP()     __NOP()
#else
#define FIFO_FAST_WR_SETUP_NOP()    do { } while (0)
#define FIFO_FAST_WR_LOW_NOP()      do { } while (0)
#define FIFO_FAST_WR_HOLD_NOP()     do { } while (0)
#define FIFO_FAST_RD_LOW_NOP()      do { } while (0)
#define FIFO_FAST_RD_HOLD_NOP()     do { } while (0)
#endif

#define DATA_BUS_SET_OUTPUT()       GPIO_OutputCmd(CH346_DATA_PORT, PC_DATA_PINS, ENABLE)
#define DATA_BUS_SET_INPUT()        GPIO_OutputCmd(CH346_DATA_PORT, PC_DATA_PINS, DISABLE)
#define DATA_BUS_READ()             ((uint8_t)(GPIO_ReadInputPort(CH346_DATA_PORT) & PC_DATA_MASK))

/* PORT_C 输出数据寄存器 (数据总线) */
#define PODRC_REG                   (*(__IO uint16_t *)(&CM_GPIO->PODRC))
/* PORT_E 原子置位/复位寄存器 (WR = PE10) */
#define POSRE_REG                   (*(__IO uint16_t *)(&CM_GPIO->POSRE))
#define PORRE_REG                   (*(__IO uint16_t *)(&CM_GPIO->PORRE))

/* PORT_E control pin masks */
#define CS_PIN_MASK                 (0x0100U)
#define RD_PIN_MASK                 (0x0200U)
#define WR_PIN_MASK                 (0x0400U)
#define A0_PIN_MASK                 (0x0800U)

#define CS_HIGH_FAST()              (POSRE_REG = CS_PIN_MASK)
#define CS_LOW_FAST()               (PORRE_REG = CS_PIN_MASK)
#define RD_HIGH_FAST()              (POSRE_REG = RD_PIN_MASK)
#define RD_LOW_FAST()               (PORRE_REG = RD_PIN_MASK)
#define WR_HIGH_FAST()              (POSRE_REG = WR_PIN_MASK)
#define WR_LOW_FAST()               (PORRE_REG = WR_PIN_MASK)
#define A0_HIGH_FAST()              (POSRE_REG = A0_PIN_MASK)
#define A0_LOW_FAST()               (PORRE_REG = A0_PIN_MASK)

static inline void Data_Bus_Write(uint8_t data)
{
    uint16_t u16Port = PODRC_REG;
    PODRC_REG = (uint16_t)((u16Port & (uint16_t)(~PC_DATA_MASK)) | ((uint16_t)data & PC_DATA_MASK));
}

#define DATA_BUS_WRITE(d)           Data_Bus_Write((uint8_t)(d))

static inline void Para_FastWrite_Byte(uint8_t data)
{
    uint16_t u16Port = PODRC_REG;
    PODRC_REG = (uint16_t)((u16Port & (uint16_t)(~PC_DATA_MASK)) | (uint16_t)data);
    FIFO_FAST_WR_SETUP_NOP();
    WR_LOW_FAST();
    FIFO_FAST_WR_LOW_NOP();
    WR_HIGH_FAST();
    FIFO_FAST_WR_HOLD_NOP();
}

static inline void Para_FastWrite_4Bytes(uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3)
{
    uint16_t u16Port = PODRC_REG & (uint16_t)(~PC_DATA_MASK);

    PODRC_REG = (uint16_t)(u16Port | (uint16_t)d0);
    FIFO_FAST_WR_SETUP_NOP();
    WR_LOW_FAST();
    FIFO_FAST_WR_LOW_NOP();
    WR_HIGH_FAST();
    FIFO_FAST_WR_HOLD_NOP();

    PODRC_REG = (uint16_t)(u16Port | (uint16_t)d1);
    FIFO_FAST_WR_SETUP_NOP();
    WR_LOW_FAST();
    FIFO_FAST_WR_LOW_NOP();
    WR_HIGH_FAST();
    FIFO_FAST_WR_HOLD_NOP();

    PODRC_REG = (uint16_t)(u16Port | (uint16_t)d2);
    FIFO_FAST_WR_SETUP_NOP();
    WR_LOW_FAST();
    FIFO_FAST_WR_LOW_NOP();
    WR_HIGH_FAST();
    FIFO_FAST_WR_HOLD_NOP();

    PODRC_REG = (uint16_t)(u16Port | (uint16_t)d3);
    FIFO_FAST_WR_SETUP_NOP();
    WR_LOW_FAST();
    FIFO_FAST_WR_LOW_NOP();
    WR_HIGH_FAST();
    FIFO_FAST_WR_HOLD_NOP();
}

#define PARA_WR_TMRA_UNIT           CM_TMRA_2
#define PARA_WR_TMRA_CH             TMRA_CH6
#define PARA_WR_TMRA_CLK_ENABLE()   FCG_Fcg2PeriphClockCmd(FCG2_PERIPH_TMRA_2, ENABLE)
#define PARA_WR_TMRA_EVT_TRIG       EVT_SRC_TMRA_2_CMP
#define PARA_WR_PIN_FUNC            GPIO_FUNC_4

#define PARA_DMA_UNIT               CM_DMA1
#define PARA_DMA_CH                 DMA_CH2
#define PARA_DMA_CLK_ENABLE()       FCG_Fcg0PeriphClockCmd(FCG0_PERIPH_DMA1 | FCG0_PERIPH_AOS, ENABLE)
#define PARA_DMA_TRIG_CH            AOS_DMA1_2
/* DMA 目标地址: PORT_C 输出数据寄存器 */
#define PARA_PODRE_ADDR             ((uint32_t)(&CM_GPIO->PODRC))

void Para_GPIO_Init(void);
void Para_Host_Write_CMD(uint8_t cmd);
void Para_Host_Write_Data(uint8_t data);
void Para_Host_ResetOfs(void);
void Para_Host_Read(void);
void Para_Host_Write(void);
void Para_Host_LoopTest(void);
void Para_Host_Test(void);

void Para_DMA_Init(void);
void Para_DMA_WriteBurst(const uint8_t *pu8Data, uint32_t u32Len);
uint8_t Para_DMA_IsDone(void);
void Para_DMA_WaitDone(void);
void Para_DMA_Stop(void);

void Para_Host_WriteSDFrame(const uint8_t *pu8FrameData, uint32_t u32FrameLen);
void Para_Host_WriteBulkCPU(const uint8_t *pu8Data, uint32_t u32Len);

#endif
