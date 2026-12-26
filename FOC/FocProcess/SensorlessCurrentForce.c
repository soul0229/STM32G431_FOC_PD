#include "FocProcessCommon.h"

static void sensor_less_current_force(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    
    pFOC->EAngle += 64;
    foc_current_loop_calc(pFOC);
}

FOC_FUNC(sensor_less_current_force) =
{
    .type       = FOC_TYPE_SENLESS_CURRENT_FORCE,
    .process    = sensor_less_current_force,
};
