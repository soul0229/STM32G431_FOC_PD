#include "MT6701.h"
#include <stdint.h>

#define MT6701_addr         0x6
#define MT6701_data_h       0x03
#define MT6701_data_l       0x04

static bool MT6701_init(void *this)
{
    // MT6701 initialization code
    Sensor_t *pSensor = (Sensor_t *)this;

    // Initialize the sensor's private data if needed
    pSensor->type = SENSOR_TYPE_MT6701;
    if(pSensor->bus_read == NULL)
    {
        return false;
    }

    if(pSensor->init_cb)
    {
        pSensor->init_cb(pSensor);
    }

    return true;
}

static bool MT6701_get_angle(void *this)
{
    Sensor_t *pSensor = (Sensor_t *)this;
    if(pSensor == NULL || pSensor->angle == NULL)
    {
        return false;
    }
    uint8_t data[2];
    pSensor->bus_read(pSensor, pSensor->dev_addr << 1, pSensor->mem_addr, &data[0], 2);
    *pSensor->angle = ((uint16_t)data[0] << 8) | data[1];

    return true;
}

const Sensor_t sensor_mt6701 = 
{
	.init		= MT6701_init,
	.getAngle 	= MT6701_get_angle,
    .dev_addr   = MT6701_addr,
    .mem_addr   = MT6701_data_h,
};
