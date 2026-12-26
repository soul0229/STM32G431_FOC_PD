#ifndef __SENSOR_H__
#define __SENSOR_H__
#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    SENSOR_TYPE_HALL        = 0,
    SENSOR_TYPE_ABZ,
    SENSOR_TYPE_MT6701,
    SENSOR_TYPE_MAX
} SensorType_t;

/* ABZ encoder is the encoder interface sensor */
#define SENSOR_TYPE_ENCODER     SENSOR_TYPE_ABZ

typedef enum
{
    DIR_BACKWARD    = -1,
    DIR_INVALID     = 0,
    DIR_FORWARD     = 1,
    DIR_MAX         = 3
} Direction_t;

/* generic parameter union passed to Sensor_register, polePairs is the common parameter */
typedef struct
{
    uint8_t         polePairs;
    SensorType_t    type;
    uint16_t        (*getCount)(void *this);
    void            (*setCount)(void *this, uint16_t count);
    bool            (*init_cb)(void *this);
    uint32_t        TimFreq;
    union
    {
        struct
        {
            uint16_t     lineNum;
        };
        struct
        {
            uint32_t     hall_angle;
        };
    };
} SensorParam_t;

typedef struct
{
    SensorType_t    type;
    bool            (*init)(void *this);
    bool            (*getAngle)(void *this);
    void            (*update)(void *this, void *priv, uint32_t);
} SensorOpts_t;

typedef struct
{
    SensorType_t    type;
    bool            (*init)(void *this);
    bool            (*getAngle)(void *this);
    void            (*update)(void *this, void *priv, uint32_t);

    void            *priv;
    void            *parent;
    SensorParam_t   *param;
    void            *priv_data;
} Sensor_t;

/* sensor const descriptor linker section, scanned by Sensor_register */
#define SENSOR_FUNC(name)   __attribute__((used, section(".sensor"))) const SensorOpts_t name##_func

#endif
