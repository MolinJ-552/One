#ifndef ADC_H
#define ADC_H

#include "main.h"

void ADC_Config(void);
void ADC_DMA_Config(void);
int32_t ADC_StartConversion(void);
int32_t ADC_DMA_Start(uint16_t *pu16Dest, uint16_t u16SampleCount);
en_flag_status_t ADC_DMA_IsTransferComplete(void);
void ADC_DMA_ClearTransferCompleteFlag(void);



#endif

