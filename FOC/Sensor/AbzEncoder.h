#ifndef __ABZ_ENCODER_H__
#define __ABZ_ENCODER_H__
#include "FocCommon.h"
#include <stdint.h>

typedef struct
{
    uint16_t    	init_avg_cnt;
    uint16_t    	last_cnt;
    float       	speed_rpm;
} AbzData_t;

#endif
