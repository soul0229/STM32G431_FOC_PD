#include "ThreePhaseHall.h"
#include <stdint.h>
#include <stdlib.h>

static const int8_t hall_dir_map[MAX_SECTOR][MAX_SECTOR] = 
{
	[SECTOR_1] = {[SECTOR_3] = DIR_BACKWARD, [SECTOR_5] = DIR_FORWARD},
	[SECTOR_5] = {[SECTOR_1] = DIR_BACKWARD, [SECTOR_4] = DIR_FORWARD},
	[SECTOR_4] = {[SECTOR_5] = DIR_BACKWARD, [SECTOR_6] = DIR_FORWARD},
	[SECTOR_6] = {[SECTOR_4] = DIR_BACKWARD, [SECTOR_2] = DIR_FORWARD},
	[SECTOR_2] = {[SECTOR_6] = DIR_BACKWARD, [SECTOR_3] = DIR_FORWARD},
	[SECTOR_3] = {[SECTOR_2] = DIR_BACKWARD, [SECTOR_1] = DIR_FORWARD},
};

static bool three_phase_hall_init(void *this)
{
	// Hall sensor initialization code
	Sensor_t *pSensor 	= (Sensor_t *)this;
	if(pSensor == NULL || pSensor->parent == NULL)
    {
        return false;
    }

	// Initialize the sensor's private data if needed
	pSensor->type 			= SENSOR_TYPE_HALL;
	HallData_t *priv_data 	= malloc(sizeof(HallData_t) + pSensor->polePairs * sizeof(state_t)); // Example of allocating private data
	if (priv_data == NULL)
	{
		return false;
	}
	memset(priv_data, 0x00, sizeof(HallData_t));
	priv_data->inc_value = FORCE_PULL;
	priv_data->trans_state = (void*)&priv_data->state_value[0][1];

	pSensor->priv_data = priv_data;

	if(pSensor->init_cb)
	{
		pSensor->init_cb(pSensor);
	}

	return true;
}


static bool three_phase_hall_get_angle(void *this)
{
	// Hall sensor initialization code
	Sensor_t *pSensor 	= (Sensor_t *)this;
	FOC_t *pFOC 		= pSensor->parent;
	HallData_t *data 	= pSensor->priv_data;
	if(data->samp_cnt < SAMPLE_CNT)
	{
		pFOC->ElectricalAngle += data->inc_value;
		return false;
	}

	// *pSensor->angle = data->trans_state[data->dir][data->sector] + data->sector_ofs;
	// data->sector_ofs += data->inc_value;

	pFOC->ElectricalAngle += data->inc_value;

	return true;
}


/* your update code */

static void three_phase_hall_update(void *this, void *priv, uint16_t speed)
{
	// Hall sensor initialization code
	Sensor_t *pSensor 	= (Sensor_t *)this;
	FOC_t *pFOC 		= pSensor->parent;
	HallData_t *data 	= pSensor->priv_data;
	Sector_t cur_sector = *(Sector_t*)priv;

	data->dir 			= hall_dir_map[data->sector][cur_sector];
	data->sector 		= cur_sector;
	data->sector_ofs 	= 0;

	// if(data->samp_cnt < SAMPLE_CNT)
	{
		// uint8_t value = 2;
		// if(data->trans_state[data->dir][cur_sector] == 0)
		// {
		// 	value = 1;
		// }
		// data->trans_state[data->dir][cur_sector] += (*pSensor->angle);
		// data->trans_state[data->dir][cur_sector] /= value;
		data->trans_state[0][data->dir][cur_sector] = pFOC->ElectricalAngle;
		data->samp_cnt++;
		return;
	}

	// data->inc_value = (data->inc_value + speed) / 2;
}

const Sensor_t sensor_three_hall = 
{
	.init		= three_phase_hall_init,
	.update		= three_phase_hall_update,
	.getAngle 	= three_phase_hall_get_angle,
};

