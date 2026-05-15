#ifndef SD_H
#define SD_H
#include "bsp_sd.h"

extern stc_sd_handle_t SdHandle;// SD card handle

int32_t SdioCard_Init(stc_sd_handle_t *pstcHost);
int32_t SdCard_Erase(void);
int32_t SdCard_RdWrMultiBlock(void);
stc_sd_handle_t *SdioCard_GetHandle(void);
int32_t SdCard_WriteBlocksDMA(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data);
int32_t SdCard_ReadBlocksDMA(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data);
int32_t SdCard_ReadBlocks(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data, uint32_t u32Timeout);
void SD_Info(void);


#endif // SD_H


