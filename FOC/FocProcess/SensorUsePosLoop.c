#include "FocCommon.h"

typedef struct
{
    float       position;      /* accumulated mechanical position, 65536 = one revolution */
    uint16_t    last_eangle;
    uint8_t     init;
} PosLoop_t;

static PosLoop_t pos_loop;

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

    if(!pos_loop.init)
    {
        pos_loop.last_eangle = pFOC->EAngle;
        pos_loop.position = 0.0f;
        pos_loop.init = 1;
    }
    else
    {
        int16_t delta = (int16_t)(pFOC->EAngle - pos_loop.last_eangle);
        pos_loop.last_eangle = pFOC->EAngle;
        pos_loop.position += (float)delta / (float)pFOC->polePairs;
    }

    /* position loop output is the speed target of the speed loop */
    pPidCtrl->calc[PID_TYPE_POS](pPidCtrl, PID_TYPE_POS, pos_loop.position);
    pFOC->tar[PID_TYPE_SPEED] = pPidCtrl->pid[PID_TYPE_POS].out;

    /* speed loop output is the Iq target of the inner current loop */
    pPidCtrl->calc[PID_TYPE_SPEED](pPidCtrl, PID_TYPE_SPEED, pFOC->speed);
    pFOC->tar[PID_TYPE_IQ] = pPidCtrl->pid[PID_TYPE_SPEED].out;
    pFOC->tar[PID_TYPE_ID] = 0.0f;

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

FOC_FUNC(sensor_use_pos_loop) =
{
    .type       = FOC_TYPE_SENUSE_POS,
    .process    = sensor_use_pos_loop,
};
