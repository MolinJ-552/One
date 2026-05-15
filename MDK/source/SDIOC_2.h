#ifndef SDIOC_2_H
#define SDIOC_2_H

#include "main.h"
#include "bsp_sd.h"

extern stc_sd_handle_t Sd2Handle;

stc_sd_handle_t *Sdio2Card_GetHandle(void);
int32_t Sdio2Card_Init(stc_sd_handle_t *pstcHost);
int32_t Sd2Card_Erase(void);
int32_t Sd2Card_RdWrMultiBlock(void);
int32_t Sd2Card_WriteBlocksDMA(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data);
int32_t Sd2Card_ReadBlocksDMA(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data);
int32_t Sd2Card_ReadBlocks(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data, uint32_t u32Timeout);
void SD2_Info(void);

#endif /* SDIOC_2_H */
