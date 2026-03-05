#ifndef SD_H
#define SD_H
#include "bsp_sd.h"

extern stc_sd_handle_t SdHandle;// SD card handle

int32_t SdioCard_Init(stc_sd_handle_t *pstcHost);
int32_t SdCard_Erase(void);
int32_t SdCard_RdWrMultiBlock(void);
stc_sd_handle_t *SdioCard_GetHandle(void);
void SdCard_ClearDmaState(void);
en_flag_status_t SdCard_IsTxComplete(void);
en_flag_status_t SdCard_HasError(void);
int32_t SdCard_WriteBlocksDMA(uint32_t u32BlockAddr, uint16_t u16BlockCount, uint8_t *pu8Data);
void SD_Info(void);


#endif // SD_H


