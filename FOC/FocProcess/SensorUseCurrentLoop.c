#include "FocProcessCommon.h"

static void sensor_use_current_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp = pFOC->pRsSamp;

    if(pRsSamp)
    {
        if(!pRsSamp->getAmpere(pRsSamp))
        {
            return;
        }
    }
    if(!foc_sensor_angle_ready(pFOC))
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
