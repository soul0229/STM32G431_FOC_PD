#ifndef __FOC_H__
#define __FOC_H__

#include <stdint.h>
#include <stdbool.h>
#include "Svpwm.h"
#include "Sensor.h"
#include "RsSamp.h"
#include "pid.h"

typedef enum
{
    PHASE_A,
    PHASE_B,
    PHASE_C,
    PHASE_NUM
} Ampere_Phase_t;

typedef enum 
{
    FOC_TYPE_SENUSE_OPEN,
    FOC_TYPE_SENUSE_CURRENT,
    FOC_TYPE_SENUSE_SPEED,
    FOC_TYPE_SENUSE_POS,
    FOC_TYPE_SENLESS_OPEN_FORCE,
    FOC_TYPE_SENLESS_CURRENT_FORCE,
    FOC_TYPE_SENLESS_HFI_CURRENT,
    FOC_TYPE_SENLESS_HFI_SPEED,
    FOC_TYPE_SENLESS_SMO_SPEED,
    FOC_TYPE_SENLESS_HFI_SMO_SPEED,
    FOC_TYPE_IDENTIFY,
    FOC_TYPE_MAX
} Foc_type_t;


typedef void (cb_t)(void *this);

typedef struct
{
    Foc_type_t      type;
    void            (*process)(void *this);
    bool            (*init)(void *this);
    void            *priv;
} FocOpts_t;

/* FOC process const descriptor linker section, scanned by FOC_init */
#define FOC_FUNC(name)  __attribute__((used, section(".foc"))) const FocOpts_t name##_func

typedef struct
{
    bool        isEnable;
    
    int16_t     ia;
    int16_t     ib;
	int16_t     ic;

    int16_t     iAlpha;
    int16_t     iBeta;

    float       id;
    float       iq;

    uint16_t    MAngle;        /* Mechanical angle, 0 ~ 65535: 0 ~ 2π */
    uint16_t    EAngle;        /* Electrical angle, 0 ~ 65535: 0 ~ 2π */
    float       speed;         /* Mechanical speed, rpm */

    float       tar[PID_TYPE_NUM];
    
    Svpwm_t     *pSvpwm;
    RsSamp_t    *pRsSamp;
    Sensor_t    *pSensor;
    PidCtrl_t   *pPidCtrl;

    uint8_t     polePairs;

    void        (*sin_cos_calc)(uint16_t angle, float *sine, float *cosine); /* angel, 0 ~ 65535: 0 ~ 2π */
    void        (*Enable)(void *this);
    void        (*Process)(void *this);
    void        (*ClarkeTransform)(void *this);
    void        (*ParkTransform)(void *this);
    void        (*ParkAntiTransform)(void *this);

    FocOpts_t   FocOpts;
    
    cb_t        *callback;
} FOC_t;

void sin_cos_65536(uint16_t angle, float *sine, float *cosine);

#endif /* FOC_h */
