#ifndef __FOC_H__
#define __FOC_H__

#include <stdint.h>
#include <stdbool.h>
#include "Svpwm.h"
#include "Sensor.h"
#include "RsSamp.h"
#include "pid.h"
#include "Observer.h"
#include "Identify.h"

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
} FocOpts_t;

/* FOC process const descriptor linker section, scanned by FOC_init */
#define FOC_FUNC(name)  __attribute__((used, section(".foc"))) const FocOpts_t name##_func

typedef struct
{
    bool        isEnable;
    Foc_type_t  type;
    
    int16_t     ia;
    int16_t     ib;
	int16_t     ic;

    int16_t     iAlpha;
    int16_t     iBeta;

    float       iq;
    float       id;

    uint16_t    MAngle;        // 机械角度 0~360度
    uint16_t    EAngle;        // 电角度 0~360度
    uint32_t    speed;         // 机械转速 rpm
    float       position;      // 累计机械位置, 65536 = 1 mechanical revolution
    uint16_t    lastEAngle;
    uint8_t     pos_init;

    float       tar[PID_TYPE_NUM];
    
    Svpwm_t     *pSvpwm;
    RsSamp_t    *pRsSamp;
    Sensor_t    *pSensor;
    PidCtrl_t   *pPidCtrl;

    uint8_t     polePairs;
    Smo_t       smo;
    Pll_t       pll;
    Pll_t       hpll;
    Hfi_t       hfi;
    HfiSmo_t    hybrid;
    Identify_t  identify;

    void        (*sin_cos_65536)(uint16_t angle, float *sine, float *cosine);
    void        (*Enable)(void *this);
    void        (*Process)(void *this);
    void        (*ClarkeTransform)(void *this);
    void        (*ParkTransform)(void *this);
    void        (*ParkAntiTransform)(void *this);

    void        (*FocType)(void *this);

    cb_t        *callback;
} FOC_t;

void sin_cos_65536(uint16_t angle, float *sine, float *cosine);

#endif /* FOC_h */
