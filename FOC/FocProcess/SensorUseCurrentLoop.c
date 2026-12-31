#include "FocCommon.h"

static void sensor_use_current_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    Sensor_t *pSensor   = pFOC->pSensor;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    if(!pSensor->getAngle(pSensor))
    {
        return;
    }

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

FOC_FUNC(sensor_use_current_loop) =
{
    .type       = FOC_TYPE_SENUSE_CURRENT,
    .process    = sensor_use_current_loop,
};
