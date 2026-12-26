#include "FocProcessCommon.h"

static void sensor_use_speed_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    if(!pRsSamp->getAmpere(pRsSamp))
    {
        return;
    }
    if(!foc_sensor_angle_ready(pFOC))
    {
        return;
    }

    /* speed loop output is the Iq target of the inner current loop */
    pPidCtrl->calc(pPidCtrl, PID_TYPE_SPEED, pFOC->speed);
    pFOC->tar[PID_TYPE_IQ] = pPidCtrl->pid[PID_TYPE_SPEED].out;

    foc_current_loop_calc(pFOC);
}

FOC_FUNC(sensor_use_speed_loop) =
{
    .type       = FOC_TYPE_SENUSE_SPEED,
    .process    = sensor_use_speed_loop,
};
