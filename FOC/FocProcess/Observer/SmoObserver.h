#ifndef __SMO_OBSERVER_H__
#define __SMO_OBSERVER_H__
#include "Observer.h"

#define SMO_RS_DEFAULT              1.0f
#define SMO_LD_DEFAULT              0.001f
#define SMO_LPF_FACTOR              0.1f
#define SMO_BOUNDARY                1.0f
#define SPLL_KP                     1200.0f
#define SPLL_KI                     100.0f
#define PLL_LPF_FACTOR              0.01f

#define SMO_OPEN_LOOP_STEP          ((uint16_t)64)
#define SMO_OPEN_LOOP_CURRENT       0.6f
#define SMO_OPEN_LOOP_MIN_TARGET    5.0f
#define SMO_SWITCH_SPEED_RPM        50.0f
#define SMO_ANGLE_ERR_LIMIT         3277
#define SMO_CHECK_CNT               40


#endif
