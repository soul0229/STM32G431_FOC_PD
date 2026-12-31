#include "FocCommon.h"
#include "ObserverLocal.h"

static const ObserverParam_t smo_observer_param = { .type = OBSERVER_TYPE_SMO };

static bool FocTypeInit(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    const ObserverParam_t *pParam = (const ObserverParam_t *)pFOC->FocOpts.priv;
    const ObserverOpts_t *pObserver = Observer_find(pParam->type);

    if(pObserver == NULL)
    {
        return false;
    }

    void *observer = pObserver->create();
    if(observer == NULL)
    {
        return false;
    }
    return Observer_register(pFOC, pObserver, observer);
}

static void sensorless_smo_speed_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    pFOC->ia = pRsSamp->currect[RESISTOR_U];
    pFOC->ib = pRsSamp->currect[RESISTOR_V];
    pFOC->ic = pRsSamp->currect[RESISTOR_W];
    pFOC->ClarkeTransform(pFOC);

    ObserverIo_t io;
    Observer_GetIo(pFOC, &io);
    Observer_calc(pFOC, &io);

    pFOC->EAngle = io.out_eangle;
    pFOC->speed = io.speed;

    if(!io.closed_loop)
    {
        if(io.iq_ref == 0.0f)
        {
            pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
            pPidCtrl->pid[PID_TYPE_IQ].out = 0.0f;
            return;
        }
        pFOC->tar[PID_TYPE_ID] = 0.0f;
        pFOC->tar[PID_TYPE_IQ] = io.iq_ref;
    }
    else
    {
        pPidCtrl->calc[PID_TYPE_SPEED](pPidCtrl, PID_TYPE_SPEED, pFOC->speed);
        pFOC->tar[PID_TYPE_ID] = 0.0f;
        pFOC->tar[PID_TYPE_IQ] = pPidCtrl->pid[PID_TYPE_SPEED].out;
    }

    pFOC->ParkTransform(pFOC);
    pFOC->id = pFOC->id * pRsSamp->toAmpere;
    pFOC->iq = pFOC->iq * pRsSamp->toAmpere;

    pPidCtrl->calc[PID_TYPE_ID](pPidCtrl, PID_TYPE_ID, pFOC->id);
    pPidCtrl->calc[PID_TYPE_IQ](pPidCtrl, PID_TYPE_IQ, pFOC->iq);
}

FOC_FUNC(sensorless_smo_speed_loop) =
{
    .type           = FOC_TYPE_SENLESS_SMO_SPEED,
    .process        = sensorless_smo_speed_loop,
    .init           = FocTypeInit,
    .priv           = (void *)&smo_observer_param,
};
