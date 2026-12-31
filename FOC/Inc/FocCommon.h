#ifndef __FOC_COMMON_H__
#define __FOC_COMMON_H__

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>

#include "pid.h"
#include "Sensor.h"
#include "Svpwm.h"
#include "RsSamp.h"
#include "FOC.h"
#include "Observer.h"

#define USE_SINCOS_TAB

#define FLOAT_PI                3.1415926535f
#define FLOAT_SQRT3 			1.732050808f
#define FLOAT_SQRT3_2 			0.866025404f
#define FLOAT_SQRT3_3 			0.577350269f

#define FOC_FREQ_HZ			    20000.0f
#define FLOAT_2PI			    6.283185307f

bool Sensor_register(FOC_t *pFOC, void *priv, SensorParam_t *param);
bool Sensor_unregister(FOC_t *pFOC);

bool Svpwm_register(FOC_t *pFOC, const PWM_t *pPWM_opts);
bool Svpwm_unregister(FOC_t *pFOC);

bool RsSamp_register(FOC_t *pFOC, const ADC_t *pADC, const RsLPF_t *pLPF);
bool RsSamp_unregister(FOC_t *pFOC);

bool PID_register(FOC_t *pFOC, const PidCtrl_t *pPidCtrl);
bool PID_unregister(FOC_t *pFOC);

bool FOC_init(FOC_t *pFOC, cb_t *cb, Foc_type_t type);
bool Observer_register(FOC_t *pFOC, const ObserverOpts_t *opts, void *priv);
void Observer_unregister(FOC_t *pFOC);

#endif
