#include "FocProcessCommon.h"

static void sensor_use_current_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    Sensor_t *pSensor = pFOC->pSensor;

    if(!pSensor->getAngle(pSensor))
    {
        return;
    }

    foc_current_loop_calc(pFOC);
}

FOC_FUNC(sensor_use_current_loop) =
{
    .type       = FOC_TYPE_SENUSE_CURRENT,
    .process    = sensor_use_current_loop,
};
