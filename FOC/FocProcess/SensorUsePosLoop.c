#include "FocCommon.h"

static void sensor_use_pos_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    Sensor_t *pSensor   = pFOC->pSensor;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    if(!pSensor->getAngle(pSensor))
    {
        return;
    }

    if(!pFOC->pos_init)
    {
        pFOC->lastEAngle = pFOC->EAngle;
        pFOC->position = 0.0f;
        pFOC->pos_init = 1;
    }
    else
    {
        int16_t delta = (int16_t)(pFOC->EAngle - pFOC->lastEAngle);
        pFOC->lastEAngle = pFOC->EAngle;
        pFOC->position += (float)delta / (float)pFOC->polePairs;
    }

    /* position loop output is the speed target of the speed loop */
    pPidCtrl->calc(pPidCtrl, PID_TYPE_POS, pFOC->position);
    pFOC->tar[PID_TYPE_SPEED] = pPidCtrl->pid[PID_TYPE_POS].out;

    /* speed loop output is the Iq target of the inner current loop */
    pPidCtrl->calc(pPidCtrl, PID_TYPE_SPEED, pFOC->speed);
    pFOC->tar[PID_TYPE_IQ] = pPidCtrl->pid[PID_TYPE_SPEED].out;
    pFOC->tar[PID_TYPE_ID] = 0.0f;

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

FOC_FUNC(sensor_use_pos_loop) =
{
    .type       = FOC_TYPE_SENUSE_POS,
    .process    = sensor_use_pos_loop,
};
