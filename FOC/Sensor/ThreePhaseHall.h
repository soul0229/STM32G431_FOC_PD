#ifndef __THREE_PHASE_HALL_H__
#define __THREE_PHASE_HALL_H__
#include "FocCommon.h"

#define SAMPLE_CNT		(600)
#define FORCE_PULL		(64)

typedef struct
{
	uint16_t 	trans_state[DIR_MAX][MAX_SECTOR];
	uint16_t 	samp_cnt;
	uint16_t 	inc_value;
	Sector_t 	sector;
	Direction_t dir;
} HallData_t;

extern const Sensor_t sensor_three_hall;

#endif
