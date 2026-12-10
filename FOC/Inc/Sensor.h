#ifndef __SENSOR_H__
#define __SENSOR_H__
#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    SENSOR_TYPE_HALL        = 0,
    SENSOR_TYPE_ENCODER,
    SENSOR_TYPE_MT6701,
    SENSOR_TYPE_MAX
} SensorType_t;

typedef enum
{
    DIR_BACKWARD    = -1,
    DIR_INVALID     = 0,
    DIR_FORWARD     = 1,
    DIR_MAX         = 3
} Direction_t;

typedef struct
{
    void            *priv;
    SensorType_t    type;
    uint8_t         polePairs;
    bool            (*init)(void *this);
    void            (*init_cb)(void *this);    
    bool            (*getAngle)(void *this);
    union
    {
        void        (*update)(void *this, void *priv, uint16_t);
        void        (*bus_read)(void *this, uint16_t dev_addr, uint16_t mem_addr, uint8_t *data, uint16_t len);
    };
    uint16_t        *angle;
    union
    {
        void        *priv_data;
        struct
        {
            uint8_t     dev_addr;
            uint8_t     mem_addr;
        };
    };
    void            *parent;
} Sensor_t;

#endif
