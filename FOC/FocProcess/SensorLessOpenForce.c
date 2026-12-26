#include "FocCommon.h"

static void sensor_less_open_force(void *this)
{
    FOC_t *pFOC         = (FOC_t *)this;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    pFOC->EAngle += 128;

    pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
    pPidCtrl->pid[PID_TYPE_IQ].out = 1.2f;
}

FOC_FUNC(sensor_less_open_force) =
{
    .type       = FOC_TYPE_SENLESS_OPEN_FORCE,
    .process    = sensor_less_open_force,
};
