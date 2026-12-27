#include "AbzEncoder.h"
#include "main.h"

#define ABZ_AVG_CNT_MAX			4096
#define ABZ_SPEED_LPF_FACTOR	0.02f

static bool abz_encoder_init(void *this)
{
	Sensor_t *pSensor 		= (Sensor_t *)this;
	SensorParam_t *param 	= pSensor->param;

	if(!param->init_cb || !param->getCount)
	{
		return false;
	}

	AbzData_t *data 	= malloc(sizeof(AbzData_t));
	if(data == NULL)
	{
		return false;
	}
	memset(data, 0x00, sizeof(AbzData_t));
	pSensor->priv_data 		= data;

	if(!param->init_cb(pSensor))
	{
		return false;
	}

	return true;
}

static bool abz_encoder_get_angle(void *this)
{
	Sensor_t *pSensor 		= (Sensor_t *)this;
	FOC_t *pFOC 			= pSensor->parent;
	AbzData_t *data 		= pSensor->priv_data;
	SensorParam_t *param 	= pSensor->param;
	PidCtrl_t *pPidCtrl 	= pFOC->pPidCtrl;

	pFOC->MAngle = param->getCount(pSensor);
	if(data->init_avg_cnt < ABZ_AVG_CNT_MAX)
	{
		pPidCtrl->pid[PID_TYPE_ID].out = 0.25f;
		pPidCtrl->pid[PID_TYPE_IQ].out = 0.0f;

		param->setCount(pSensor, 0);
		pFOC->EAngle = 0;
		data->last_cnt = 0;
		data->speed_rpm = 0.0f;
		pFOC->speed = 0.0f;
		data->init_avg_cnt++;
		return false;
	}

	pFOC->EAngle = 65536 * pFOC->MAngle / (float)param->lineNum * param->polePairs;

	/* mechanical speed from encoder count delta over one FOC period */
	int16_t delta = (int16_t)(pFOC->MAngle - data->last_cnt);
	data->last_cnt = pFOC->MAngle;

	float speed_now = (float)delta * 60.0f * FOC_FREQ_HZ / (float)param->lineNum;
	data->speed_rpm += (speed_now - data->speed_rpm) * ABZ_SPEED_LPF_FACTOR;

	pFOC->speed = data->speed_rpm;
	return true;
}

SENSOR_FUNC(sensor_abz) =
{
	.type		= SENSOR_TYPE_ABZ,
	.init		= abz_encoder_init,
	.getAngle	= abz_encoder_get_angle,
};

