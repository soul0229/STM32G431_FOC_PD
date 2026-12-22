#include "AbzEncoder.h"
#include "main.h"

static bool abz_encoder_init(void *this)
{
	Sensor_t *pSensor 		= (Sensor_t *)this;
	SensorParam_t *param 	= pSensor->param;

	if(!param->init_cb)
	{
		return false;
	}

	AbzData_t *data 	= (AbzData_t *)malloc(sizeof(AbzData_t));
	if(data == NULL)
	{
		return false;
	}
	memset(data, 0x00, sizeof(AbzData_t));

	pSensor->type 			= SENSOR_TYPE_ABZ;
	pSensor->priv_data 		= data;

	data->counts_per_rev 	= 4 * (int32_t)param->lineNum;
	data->elec_period 		= 65536 * data->counts_per_rev;

	if(!param->init_cb(pSensor))
	{
		return false;
	}

	TIM_HandleTypeDef *htim = (TIM_HandleTypeDef *)pSensor->priv;
	data->last_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(htim);

	return true;
}

static bool abz_encoder_get_angle(void *this)
{
	Sensor_t *pSensor 	= (Sensor_t *)this;
	FOC_t *pFOC 		= pSensor->parent;
	AbzData_t *data 	= pSensor->priv_data;
	TIM_HandleTypeDef *htim = (TIM_HandleTypeDef *)pSensor->priv;

	uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
	int16_t delta = (int16_t)(cnt - data->last_cnt);
	data->last_cnt = cnt;

	/* timer encoder interface has already counted the quadrature edges */
	data->acc += (int32_t)delta * 65536 * pSensor->param->polePairs;
	data->acc %= data->elec_period;
	if(data->acc < 0)
	{
		data->acc += data->elec_period;
	}

	pFOC->EAngle = (uint16_t)(data->acc / data->counts_per_rev);
	pFOC->speed = (float)delta * 60.0f * FOC_FREQ_HZ / (float)data->counts_per_rev;

	return true;
}

static void abz_encoder_update(void *this, void *priv, uint32_t speed)
{
	/* hardware encoder interface counts automatically */
	(void)this;
	(void)priv;
	(void)speed;
}

SENSOR_FUNC(sensor_abz) =
{
	.type		= SENSOR_TYPE_ABZ,
	.init		= abz_encoder_init,
	.getAngle	= abz_encoder_get_angle,
	.update		= abz_encoder_update,
};

