#include "FocProcessCommon.h"

static void sensor_less_current_force(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;

    pFOC->EAngle += 64;

    if(pRsSamp)
    {
        if(!pRsSamp->getAmpere(pRsSamp))
        {
            return;
        }
    }

    pFOC->EAngle += 128;

    foc_current_loop_calc(pFOC);
}

FOC_FUNC(sensor_less_current_force) =
{
    .type       = FOC_TYPE_SENLESS_CURRENT_FORCE,
    .process    = sensor_less_current_force,
};
