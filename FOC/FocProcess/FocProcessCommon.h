#ifndef __FOC_PROCESS_COMMON_H__
#define __FOC_PROCESS_COMMON_H__
#include "FocCommon.h"

bool foc_sensor_angle_ready(FOC_t *pFOC);
void foc_current_loop_calc(FOC_t *pFOC);

#endif
