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
	Sensor_t *pSensor 		= (Sensor_t *)this;
	SensorParam_t *param 	= pSensor->param;
	if(pSensor == NULL || pSensor->priv== NULL || pSensor->parent == NULL)
    {
        return false;
    }

	HallData_t *priv_data 	= malloc(sizeof(HallData_t) + sizeof(trans_data_t));
	if (priv_data == NULL)
	{
		return false;
	}
	memset(priv_data, 0x00, sizeof(HallData_t) + sizeof(trans_data_t));

	pSensor->type 			= SENSOR_TYPE_HALL;
	priv_data->trans_state 	= &priv_data->trans_data[0].data[DIR_FORWARD];
	pSensor->priv_data 		= priv_data;

	if(!param->init_cb)
	{
		return false;
	}
	return param->init_cb(pSensor);
}


static bool three_phase_hall_get_angle(void *this)
{
	Sensor_t *pSensor 	= (Sensor_t *)this;
	FOC_t *pFOC 		= pSensor->parent;
	HallData_t *data 	= pSensor->priv_data;
	if(data->samp_cnt < SAMPLE_CNT)
	{
		/* Self learning: sweep the electrical angle forward and backward,
		   update() records the angle at every hall transition. */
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

	if(data->dir == DIR_FORWARD)
	{
		pFOC->EAngle = data->trans_state[data->dir][data->sector] + data->sector_ofs;
	}
	else
	{
		pFOC->EAngle = data->trans_state[data->dir][data->sector] - data->sector_ofs;
	}

	/* extrapolate inside the current 60 degree sector, stop at the next transition */
	data->sector_ofs += data->inc_value;
	if(data->sector_ofs > HALL_SECTOR_ANGLE)
	{
		/* reached the next sector boundary but no hall edge arrived: rotor is stalled */
		data->sector_ofs = HALL_SECTOR_ANGLE;
		if(++data->stall_cnt > HALL_STALL_CNT)
		{
			pFOC->speed = 0.0f;
		}
	}
	else
	{
		data->stall_cnt = 0;
		pFOC->speed = (data->dir == DIR_FORWARD) ? data->speed_rpm : -data->speed_rpm;
	}

	return true;
}

static void three_phase_hall_update(void *this, void *priv, uint32_t speed)
{
	Sensor_t *pSensor 	= (Sensor_t *)this;
	FOC_t *pFOC 		= pSensor->parent;
	HallData_t *priv_d 	= pSensor->priv_data;
	Sector_t cur_sector = *(Sector_t*)priv;

	priv_d->dir 		= hall_dir_map[priv_d->sector][cur_sector];
	priv_d->sector 		= cur_sector;
	priv_d->sector_ofs 	= 0;
	priv_d->stall_cnt 	= 0;

	/* speed is the hall timer ticks of one 60 degree electrical sector */
	if(speed)
	{
		uint32_t inc = (uint32_t)HALL_SECTOR_ANGLE * (uint32_t)(pSensor->param->TimFreq / FOC_FREQ_HZ) / speed;
		priv_d->inc_value = (uint16_t)((priv_d->inc_value + inc) / 2);

		float rpm = 10.0f * (float)pSensor->param->TimFreq / ((float)speed * pSensor->param->polePairs);
		priv_d->speed_rpm = (priv_d->speed_rpm + rpm) * 0.5f;
	}

	if(priv_d->samp_cnt < SAMPLE_CNT)
	{
		if(priv_d->dir != DIR_INVALID)
		{
			priv_d->trans_state[priv_d->dir][cur_sector] = pFOC->EAngle;
		}

		priv_d->samp_cnt++;
	}
}

SENSOR_FUNC(sensor_three_hall) = 
{
	.type		= SENSOR_TYPE_HALL,
	.init		= three_phase_hall_init,
	.getAngle	= three_phase_hall_get_angle,
	.update		= three_phase_hall_update,
};


