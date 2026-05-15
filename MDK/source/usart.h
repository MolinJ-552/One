#ifndef USART_H
#define USART_H

#include <stdint.h>

/* 命令定义 */
#define USART_CMD_NONE      (0x00U)
#define USART_CMD_READOUT   (0x01U)  /* 上位机发送 "RD" + 帧数(4字节LE) 进入读取模式 */
#define USART_CMD_RECORD    (0x02U)  /* 上位机发送 "RC" 进入记录模式 (默认) */

void USART_Init(void);
void USART_EnableRxInt(void);
uint8_t USART_HasCommand(void);
uint8_t USART_GetCommand(void);
uint32_t USART_GetReadFrameCount(void);  /* 获取上位机指定的读取帧数 */

#endif
