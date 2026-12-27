#include "FocCommon.h"

static void sensor_use_open(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    Sensor_t *pSensor   = pFOC->pSensor;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    if(!pSensor->getAngle(pSensor))
    {
        return;
    }

    pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
    pPidCtrl->pid[PID_TYPE_IQ].out = 0.25f;
}

FOC_FUNC(sensor_use_open) =
{
    .type       = FOC_TYPE_SENUSE_OPEN,
    .process    = sensor_use_open,
};
