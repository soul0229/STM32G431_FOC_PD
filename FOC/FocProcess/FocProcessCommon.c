#include "FocProcessCommon.h"

void foc_current_loop_calc(FOC_t *pFOC)
{
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    pFOC->ia = pRsSamp->currect[RESISTOR_U];
    pFOC->ib = pRsSamp->currect[RESISTOR_V];
    pFOC->ic = pRsSamp->currect[RESISTOR_W];

    pFOC->ClarkeTransform(pFOC);
    pFOC->ParkTransform(pFOC);

    pFOC->id = pFOC->id * pRsSamp->toAmpere;
    pFOC->iq = pFOC->iq * pRsSamp->toAmpere;

    pPidCtrl->calc(pPidCtrl, PID_TYPE_ID, pFOC->id);
    pPidCtrl->calc(pPidCtrl, PID_TYPE_IQ, pFOC->iq);
}
