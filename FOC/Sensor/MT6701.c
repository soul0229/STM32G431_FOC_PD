#include "MT6701.h"

#define MT6701_addr         0x6
#define MT6701_data_h       0x03
#define MT6701_data_l       0x04

static bool MT6701_init(void *this)
{
    Sensor_t *pSensor       = (Sensor_t *)this;
    SensorParam_t *param 	= pSensor->param;
    if(pSensor == NULL || pSensor->priv== NULL || pSensor->parent == NULL)
    {
        return false;
    }

    pSensor->type = SENSOR_TYPE_MT6701;
    mt6701_data_t *data = malloc(sizeof(mt6701_data_t));
    if(!data) 
    {
        return false;
    }
    memset(data, 0x0, sizeof(mt6701_data_t));
    pSensor->priv_data = data;

    if(param->init_cb)
    {
        param->init_cb(pSensor);
    }

    return true;
}

static bool MT6701_get_angle(void *this)
{
    Sensor_t *pSensor      = (Sensor_t *)this;
    mt6701_data_t *data    = pSensor->priv_data;
    FOC_t *pFOC            = pSensor->parent;

    if(data->init_avg_cnt < MT6701_INIT_AGV_CNT)
    {
        if(++data->init_avg_cnt > (MT6701_INIT_AGV_CNT >> 1))
        {
            data->ele_offset += pFOC->MAngle;
            if(data->init_avg_cnt == MT6701_INIT_AGV_CNT)
            {
                data->ele_offset /= (MT6701_INIT_AGV_CNT >> 1);
            }
        }

        pFOC->EAngle = 0;
        return false;
    }
    
    pFOC->EAngle = (pFOC->MAngle - data->ele_offset) * pSensor->param->polePairs;
    return true;
}

SENSOR_FUNC(sensor_mt6701) = 
{
    .type      = SENSOR_TYPE_MT6701,
	.init		= MT6701_init,
	.getAngle 	= MT6701_get_angle,
};
