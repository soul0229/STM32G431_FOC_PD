#ifndef __ABZ_ENCODER_H__
#define __ABZ_ENCODER_H__
#include "FocCommon.h"

typedef struct
{
	uint16_t	last_cnt;
	int32_t		acc;
	int32_t		counts_per_rev;
	int32_t		elec_period;
} AbzData_t;

#endif
