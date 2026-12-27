#include "FocCommon.h"

static void identify_process(void *this)
{
    Identify_Calc((FOC_t *)this);
}

FOC_FUNC(identify_process) =
{
    .type       = FOC_TYPE_IDENTIFY,
    .process    = identify_process,
};
