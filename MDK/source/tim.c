#include "tim.h"

#define TIM4_UNIT (CM_TMR4_1)
#define TIM4_CLK_ENABLE() (FCG_Fcg2PeriphClockCmd(FCG2_PERIPH_TMR4_1, ENABLE))

#define TIM4_COUNT_CLK_DIV (TMR4_CLK_DIV2)
#define TIM4_PERIOD_VALUE (499U)
/* SCMP must be within counter range [0, PERIOD-1], otherwise compare event may never occur */
#define TIM4_SCMP0_VALUE (498U)

void TIM_Config(void)
{
    stc_tmr4_init_t stcTmr4Init;
    stc_tmr4_evt_init_t stcTmr4EvtInit;

    TIM4_CLK_ENABLE();

    (void)TMR4_StructInit(&stcTmr4Init);
    stcTmr4Init.u16ClockSrc = TMR4_CLK_SRC_INTERNCLK;
    stcTmr4Init.u16ClockDiv = TIM4_COUNT_CLK_DIV;
    stcTmr4Init.u16CountMode = TMR4_MD_SAWTOOTH;
    stcTmr4Init.u16PeriodValue = TIM4_PERIOD_VALUE;
    (void)TMR4_Init(TIM4_UNIT, &stcTmr4Init);

    (void)TMR4_EVT_StructInit(&stcTmr4EvtInit);
    stcTmr4EvtInit.u16Mode = TMR4_EVT_MD_CMP;
    stcTmr4EvtInit.u16CompareValue = TIM4_SCMP0_VALUE;
    stcTmr4EvtInit.u16OutputEvent = TMR4_EVT_OUTPUT_EVT0;
    stcTmr4EvtInit.u16MatchCond = TMR4_EVT_MATCH_CNT_UP;
    (void)TMR4_EVT_Init(TIM4_UNIT, TMR4_EVT_CH_UH, &stcTmr4EvtInit);

    TMR4_Start(TIM4_UNIT);
}
