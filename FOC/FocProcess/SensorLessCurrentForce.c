#include "FocCommon.h"

static void sensor_less_current_force(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    pFOC->EAngle += 64;

    pFOC->ia = pRsSamp->currect[RESISTOR_U];
    pFOC->ib = pRsSamp->currect[RESISTOR_V];
    pFOC->ic = pRsSamp->currect[RESISTOR_W];

    pFOC->ClarkeTransform(pFOC);
    pFOC->ParkTransform(pFOC);

    pFOC->id = pFOC->id * pRsSamp->toAmpere;
    pFOC->iq = pFOC->iq * pRsSamp->toAmpere;

    pPidCtrl->calc[PID_TYPE_ID](pPidCtrl, PID_TYPE_ID, pFOC->id);
    pPidCtrl->calc[PID_TYPE_IQ](pPidCtrl, PID_TYPE_IQ, pFOC->iq);
}

FOC_FUNC(sensor_less_current_force) =
{
    .type       = FOC_TYPE_SENLESS_CURRENT_FORCE,
    .process    = sensor_less_current_force,
};
