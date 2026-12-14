#include "ThreePhaseHall.h"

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
	Sensor_t *pSensor 	= (Sensor_t *)this;
	if(pSensor == NULL || pSensor->parent == NULL)
    {
        return false;
    }

	HallData_t *priv_data 	= malloc(sizeof(HallData_t));
	if (priv_data == NULL)
	{
		return false;
	}
	memset(priv_data, 0x00, sizeof(HallData_t));

	pSensor->type 			= SENSOR_TYPE_HALL;
	pSensor->priv_data 		= priv_data;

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
		if (data->samp_cnt < (SAMPLE_CNT >> 1)) 
		{
			pFOC->EAngle += FORCE_PULL;
		}
		else
		{
			pFOC->EAngle -= FORCE_PULL;
		}
		
		return false;
	}

	pFOC->EAngle += data->inc_value;

	return true;
}

static void three_phase_hall_update(void *this, void *priv, uint16_t speed)
{
	Sensor_t *pSensor 	= (Sensor_t *)this;
	FOC_t *pFOC 		= pSensor->parent;
	HallData_t *priv_d 	= pSensor->priv_data;
	Sector_t cur_sector = *(Sector_t*)priv;

	priv_d->dir 		= hall_dir_map[priv_d->sector][cur_sector];
	priv_d->sector 		= cur_sector;
	uint16_t *dir_data 	= priv_d->trans_state[priv_d->dir];

	if(priv_d->samp_cnt < SAMPLE_CNT)
	{
		if(dir_data[cur_sector] != 0)
		{
			dir_data[cur_sector] = (uint16_t)((dir_data[cur_sector] + (uint32_t)pFOC->EAngle) / 2);
		}
		else
		{
			dir_data[cur_sector] = (uint16_t)pFOC->EAngle;
		}

		priv_d->samp_cnt++;
		return;
	}

	priv_d->inc_value = (priv_d->inc_value + speed) / 2;
}

const Sensor_t sensor_three_hall = 
{
	.init		= three_phase_hall_init,
	.update		= three_phase_hall_update,
	.getAngle 	= three_phase_hall_get_angle,
	.polePairs	= 6
};

