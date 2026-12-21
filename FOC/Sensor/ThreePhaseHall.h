#ifndef __THREE_PHASE_HALL_H__
#define __THREE_PHASE_HALL_H__
#include "FocCommon.h"

#define SAMPLE_CNT		(600)
#define FORCE_PULL		((uint16_t)64)

#define HALL_SECTOR_ANGLE	((uint16_t)(65536u / 6u))
#define HALL_TIMER_CLK_HZ	(168000000u)
#define HALL_STALL_CNT		(200)

typedef struct
{
	uint16_t 	data[DIR_MAX][MAX_SECTOR];
} trans_data_t;

typedef struct
{
	uint16_t 		(*trans_state)[MAX_SECTOR];
	uint16_t 		samp_cnt;
	uint16_t 		inc_value;		/* 每个FOC周期的电角度增量, uint16_t 0~360度 */
	uint16_t 		sector_ofs;		/* 当前扇区内累计的电角度, uint16_t 0~360度 */
	float 			speed_rpm;		/* 机械转速 rpm */
	uint16_t 		stall_cnt;
	Sector_t 		sector;
	Direction_t 	dir;
	trans_data_t 	trans_data[0];
} HallData_t;

extern const Sensor_t sensor_three_hall;

#endif
