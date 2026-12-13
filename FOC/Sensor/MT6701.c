#include "MT6701.h"
#include <stdbool.h>
#include <stdint.h>

#define MT6701_addr         0x6
#define MT6701_data_h       0x03
#define MT6701_data_l       0x04

static bool MT6701_init(void *this)
{
    Sensor_t *pSensor = (Sensor_t *)this;
    if(pSensor == NULL || pSensor->parent == NULL)
    {
        return false;
    }

    pSensor->type = SENSOR_TYPE_MT6701;
    if(pSensor->bus_read == NULL)
    {
        return false;
    }
    mt6701_data_t *data = malloc(sizeof(mt6701_data_t));
    if(!data) 
    {
        return false;
    }
    memset(data, 0x0, sizeof(mt6701_data_t));

    *data = (mt6701_data_t)
    {
        .dev_addr = MT6701_addr,
        .mem_addr = MT6701_data_h
    };

    pSensor->priv_data = data;

    if(pSensor->init_cb)
    {
        pSensor->init_cb(pSensor);
    }

    return true;
}

static bool MT6701_get_angle(void *this)
{
    Sensor_t *pSensor      = (Sensor_t *)this;
    mt6701_data_t *data    = pSensor->priv_data;
    FOC_t *pFOC            = pSensor->parent;

    pSensor->bus_read(pSensor, data->dev_addr << 1, data->mem_addr, data->read_data, 2);
    pFOC->MAngle = ((uint16_t)data->read_data[0] << 8) | data->read_data[1];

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
    
    pFOC->EAngle = (pFOC->MAngle - data->ele_offset) * pSensor->polePairs;
    return true;
}

const Sensor_t sensor_mt6701 = 
{
	.init		= MT6701_init,
	.getAngle 	= MT6701_get_angle,
    .polePairs  = 7
};
