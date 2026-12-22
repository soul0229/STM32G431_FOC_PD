#include "FocCommon.h"

extern const SensorOpts_t __sensor_start[];
extern const SensorOpts_t __sensor_end[];

static const SensorOpts_t *sensor_find(SensorType_t type)
{
	uint32_t count = ((uint32_t)__sensor_end - (uint32_t)__sensor_start) / sizeof(SensorOpts_t);
	for(uint32_t i = 0; i < count; i++)
	{
		if(__sensor_start[i].type == type)
		{
			return &__sensor_start[i];
		}
	}
	return NULL;
}

bool Sensor_register(FOC_t *pFOC, void *priv, SensorParam_t *param)
{
	if(pFOC == NULL || param == NULL)
	{
		return false;
	}

	const SensorOpts_t *pOpts = sensor_find(param->type);
	if(pOpts == NULL)
	{
		return false;
	}

	Sensor_t *pSensor = (Sensor_t *)malloc(sizeof(Sensor_t));
	if(pSensor == NULL)
	{
		return false;
	}
	memset(pSensor, 0x00, sizeof(Sensor_t));

	pSensor->param = (SensorParam_t *)malloc(sizeof(SensorParam_t));
	if(pSensor->param == NULL)
	{
		return false;
	}
	memset(pSensor->param, 0x00, sizeof(SensorParam_t));

	*((SensorOpts_t *)pSensor) 	= *pOpts; // Copy the SensorOpts_t structure to the allocated memory
	*(pSensor->param) 			= *param;
	pSensor->priv 				= priv;
	pSensor->parent 			= pFOC;

	pFOC->pSensor 				= pSensor;
	return true;
}

bool Sensor_unregister(FOC_t *pFOC)
{
	if(pFOC == NULL)
	{
		return false;
	}

	if(pFOC->pSensor)
	{
		Sensor_t *pSensor = pFOC->pSensor;
		if(pSensor->priv_data)
		{
			free(pSensor->priv_data);
			pSensor->priv_data = NULL;
		}

		if(pSensor->param)
		{
			free(pSensor->param);
			pSensor->param = NULL;
		}

		free(pFOC->pSensor);
		pFOC->pSensor = NULL;
	}
	
	return true; // Sensor unregistered successfully
}
