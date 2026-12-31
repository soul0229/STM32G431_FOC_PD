#include "main.h"
#include "FocCommon.h"
#include "Motor_port_template_G431.h"
#include "ThreePhaseHall.h"
#include "MT6701.h"
#include <stdint.h>

/* debug output info */
extern UART_HandleTypeDef huart3;
const FocParam_t default_param = {.header  = 0x55aa,.tail = 0xaa55};
FocParam_t param_buff[PRINTF_BUF_NUM * PRINTF_SUBBUF_NUM];
FocParam_t *param = param_buff;

/* my three phase hall motor pid param. */
const pid_t my_hall_motor[PID_TYPE_NUM] = 
{
	[PID_TYPE_ID] = {.kp = 1.5f, .ki = 0.30f, .kd = 1.800f, .integral_limit = 5.0f, .output_limit = 5.0f},
	[PID_TYPE_IQ] = {.kp = 1.5f, .ki = 0.80f, .kd = 0.800f, .integral_limit = 5.0f, .output_limit = 5.0f},
	/* speed loop: feedback rpm, output is the Iq target (A) */
	[PID_TYPE_SPEED] = {.kp = 0.001f, .ki = 0.000005f, .kd = 0.0f, .integral_limit = 200000.0f, .output_limit = 1.5f},
	/* position loop: feedback 65536 counts per mech rev, output is the speed target (rpm) */
	[PID_TYPE_POS] = {.kp = 0.02f, .ki = 0.0f, .kd = 0.0f, .integral_limit = 0.0f, .output_limit = 300.0f}
};

/* pwm */
static void SetTIMxUVWIChannelHighLeaveTimePWM(void *priv, uint16_t *time)
{
	TIM_HandleTypeDef *htim = priv;
	htim->Instance->CCR1 = time[PHASE_U];
	htim->Instance->CCR2 = time[PHASE_V];
	htim->Instance->CCR3 = time[PHASE_W];
	htim->Instance->CCR4 = time[PHASE_INT];
}

static void TimerxChannel4ITEnable(void *priv, bool isEnable)
{
	TIM_HandleTypeDef *htim = priv;
	
    if(isEnable) {
			HAL_TIM_PWM_Start(htim,TIM_CHANNEL_1);
			HAL_TIM_PWM_Start(htim,TIM_CHANNEL_2);
			HAL_TIM_PWM_Start(htim,TIM_CHANNEL_3);

			HAL_TIMEx_PWMN_Start(htim,TIM_CHANNEL_1);
			HAL_TIMEx_PWMN_Start(htim,TIM_CHANNEL_2);
			HAL_TIMEx_PWMN_Start(htim,TIM_CHANNEL_3);
			
			HAL_TIM_PWM_Start_IT(htim,TIM_CHANNEL_4);
			HAL_TIM_Base_Start_IT(htim);

    } else {
			HAL_TIM_PWM_Stop(htim,TIM_CHANNEL_1);
			HAL_TIM_PWM_Stop(htim,TIM_CHANNEL_2);
			HAL_TIM_PWM_Stop(htim,TIM_CHANNEL_3);

			HAL_TIMEx_PWMN_Stop(htim,TIM_CHANNEL_1);
			HAL_TIMEx_PWMN_Stop(htim,TIM_CHANNEL_2);
			HAL_TIMEx_PWMN_Stop(htim,TIM_CHANNEL_3);
			
			HAL_TIM_PWM_Stop_IT(htim,TIM_CHANNEL_4);
			HAL_TIM_Base_Stop_IT(htim);
    }
}

static const PWM_t pwmOptDefault = 
{
	.enable 	= TimerxChannel4ITEnable,
	.setPWM 	= SetTIMxUVWIChannelHighLeaveTimePWM,
	.udc		= 5.0f,
	.cycle		= 4199
};


/* adc */
static void RsSampleADCInit(void *this)
{
	ADC_t *pADC	= (ADC_t *)this;
	ADC_HandleTypeDef *phadc = pADC->priv;
	HAL_ADCEx_Calibration_Start(phadc, ADC_SINGLE_ENDED);
	HAL_ADC_Start_DMA(phadc, (uint32_t *)pADC->sampValue, pADC->resistor_num);
}

static bool getRsSampleValue(void *this, int16_t *currect)
{
	ADC_t *pADC	= (ADC_t *)this;
	
	if(pADC->Average_cnt < ADC_AVERAGE_NUM)
	{
		pADC->offset[RESISTOR_U] += pADC->sampValue[RESISTOR_U];
		pADC->offset[RESISTOR_V] += pADC->sampValue[RESISTOR_V];
		pADC->offset[RESISTOR_W] += pADC->sampValue[RESISTOR_W];

		if(++(pADC->Average_cnt) == ADC_AVERAGE_NUM)
		{
			pADC->offset[RESISTOR_U] /= ADC_AVERAGE_NUM;
			pADC->offset[RESISTOR_V] /= ADC_AVERAGE_NUM;
			pADC->offset[RESISTOR_W] /= ADC_AVERAGE_NUM;
		}

		return false;
	}

	currect[RESISTOR_U] = pADC->sampValue[RESISTOR_U] - pADC->offset[RESISTOR_U];
	currect[RESISTOR_V] = pADC->sampValue[RESISTOR_V] - pADC->offset[RESISTOR_V];
	currect[RESISTOR_W] = pADC->sampValue[RESISTOR_W] - pADC->offset[RESISTOR_W];
	
	return true;
}

static const ADC_t adcDefaultCfg = 
{
	.init 						= RsSampleADCInit,
	.getSample 					= getRsSampleValue,
	.amplifier 					= 11.0f,
	.RefVolt 					= 3.3f,
	.maxValue					= 4096,
	.mOhm 						= 30,
	.resistor_num				= 3,
};

typedef struct
{
	float 		alpha;
	int16_t     preValue[RESISTOR_MAX];
} LPF_data_t;

static bool LPF_Init(void* this) 
{
	RsLPF_t *pFilter = (RsLPF_t *)this;
    float RC = 1.0f / (2.0f * FLOAT_PI * pFilter->cutOffFreq);
    float Ts = 1.0f / pFilter->sampFreq;

	LPF_data_t *pLPF_data = (LPF_data_t*)malloc(sizeof(LPF_data_t));
	if(pLPF_data == NULL)
	{
		return false;
	}
	memset(pLPF_data, 0x00, sizeof(LPF_data_t));
    pLPF_data->alpha = Ts / (Ts + RC);

	pFilter->priv_data = pLPF_data;

	return true;
}


static void LPF_Fliter_Update(void* this, int16_t *phase)
{
	RsLPF_t *pFilter 		= (RsLPF_t *)this;
	LPF_data_t *pLPF_data 	= (LPF_data_t *)pFilter->priv_data;

	if(pLPF_data->preValue[RESISTOR_U] + pLPF_data->preValue[RESISTOR_U] + pLPF_data->preValue[RESISTOR_U] == 0)
	{
		pLPF_data->preValue[RESISTOR_U] = phase[RESISTOR_U];
	   	pLPF_data->preValue[RESISTOR_V] = phase[RESISTOR_V];
        pLPF_data->preValue[RESISTOR_W] = phase[RESISTOR_W];
	}

    pLPF_data->preValue[RESISTOR_U] = phase[RESISTOR_U] = pLPF_data->alpha * phase[RESISTOR_U] + (1.0f - pLPF_data->alpha) * pLPF_data->preValue[RESISTOR_U];
	pLPF_data->preValue[RESISTOR_V] = phase[RESISTOR_V] = pLPF_data->alpha * phase[RESISTOR_V] + (1.0f - pLPF_data->alpha) * pLPF_data->preValue[RESISTOR_V];
	pLPF_data->preValue[RESISTOR_W] = phase[RESISTOR_W] = pLPF_data->alpha * phase[RESISTOR_W] + (1.0f - pLPF_data->alpha) * pLPF_data->preValue[RESISTOR_W];

}

static const RsLPF_t RsLPFcDefaultCfg = 
{
	.init 			= LPF_Init,
	.fliter			= LPF_Fliter_Update,
	.cutOffFreq 	= 1000,
	.sampFreq 		= 20000
};

/* pid */
typedef struct
{
	float 		last_error;
	float 		prev_error;
	float 		integral;
} pid_priv_data_t;

bool PID_init(void *this)
{
	PidCtrl_t *pPidCtrl = (PidCtrl_t *)this;
	pPidCtrl->priv_data = malloc(sizeof(pid_priv_data_t) * PID_TYPE_NUM);
	if(!pPidCtrl->priv_data)
	{
		return false;
	}
	memset(pPidCtrl->priv_data, 0x00, sizeof(pid_priv_data_t) * PID_TYPE_NUM);
	return true;
}

void PID_reset(void *this)
{
	PidCtrl_t *pPidCtrl = (PidCtrl_t *)this;
	pid_t *pPid = pPidCtrl->pid;
	FOC_t *pFOC = pPidCtrl->parent;

	for(int i = 0; i < PID_TYPE_NUM; i++)
	{
		pPid[i].out = 0.0f;
	}
	memset(pPidCtrl->priv_data, 0x00, sizeof(pid_priv_data_t) * PID_TYPE_NUM);
	memset(pFOC->tar, 0x00, sizeof(pFOC->tar));
}

void PID_calc(void *this, PID_type_t type, float feedback)
{
	PidCtrl_t *pPidCtrl = (PidCtrl_t *)this;
	pid_priv_data_t *pPrivData = &((pid_priv_data_t *)pPidCtrl->priv_data)[type];
	pid_t *pPid = &pPidCtrl->pid[type];
	FOC_t *pFOC = pPidCtrl->parent;

	float error = pFOC->tar[type] - feedback;
	pPrivData->integral += error;

	// Anti-windup
	if (pPrivData->integral > pPid->integral_limit) {
		pPrivData->integral = pPid->integral_limit;
	} else if (pPrivData->integral < -pPid->integral_limit) {
		pPrivData->integral = -pPid->integral_limit;
	}

	float derivative = error - pPrivData->last_error;

	pPid->out = pPid->kp * error + pPid->ki * pPrivData->integral + pPid->kd * derivative;

	// Output limit
	if (pPid->out > pPid->output_limit) {
		pPid->out = pPid->output_limit;
	} else if (pPid->out < -pPid->output_limit) {
		pPid->out = -pPid->output_limit;
	}

	pPrivData->last_error = error;
}

const PidCtrl_t pidCtrlDefault = 
{
	.init 					= PID_init,
	.reset 					= PID_reset,
	.calc[PID_TYPE_ID] 		= PID_calc,
	.calc[PID_TYPE_IQ] 		= PID_calc,
	.calc[PID_TYPE_SPEED] 	= PID_calc,
	.calc[PID_TYPE_POS] 	= PID_calc,
	.pid[PID_TYPE_ID] 		= my_hall_motor[PID_TYPE_ID],
	.pid[PID_TYPE_IQ] 		= my_hall_motor[PID_TYPE_IQ],
	.pid[PID_TYPE_SPEED] 	= my_hall_motor[PID_TYPE_SPEED],
	.pid[PID_TYPE_POS] 		= my_hall_motor[PID_TYPE_POS],
};

void foc_call_back(void *this)
{
	static uint32_t counter = 0;
	FOC_t *pFOC = this;
	// // Svpwm_t *pSvpwm     = pFOC->pSvpwm;
    // RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    Sensor_t *pSensor   = pFOC->pSensor;

	// param->adc_value[RESISTOR_U] = pRsSamp->currect[RESISTOR_U];
    // param->adc_value[RESISTOR_V] = pRsSamp->currect[RESISTOR_V];
    // param->adc_value[RESISTOR_W] = pRsSamp->currect[RESISTOR_W];
	// param->cur[PID_TYPE_ID] = pFOC->id;
	// param->cur[PID_TYPE_IQ] = pFOC->iq;
	// param->cur[PID_TYPE_SPEED] = pFOC->speed;
	// param->tar[PID_TYPE_ID] = pFOC->tar[PID_TYPE_ID];
	// param->tar[PID_TYPE_IQ] = pFOC->tar[PID_TYPE_IQ];
	// param->tar[PID_TYPE_SPEED] = pFOC->tar[PID_TYPE_SPEED];
	param->angle = pFOC->EAngle;
	if(pSensor && pSensor->type == SENSOR_TYPE_HALL)
	{
		HallData_t *data = pSensor->priv_data;
		param->sector = data->sector;
		param->dir = data->dir;
		param->speed = data->speed;
	}
	else
	{
		param->sector = 0;
		param->dir = 0;
		param->speed = (uint32_t)(int32_t)(pFOC->speed * 100.0f);
	}


	// param->Id_out = pFOC->idPID.out;
    // param->Iq_out = pFOC->iqPID.out;

	// param->angle		= *pSensor->angle;
	// // param->hall_angle 	= data->trans_state[0][data->dir][data->sector];
	// // param->dir			= data->dir;
	// // param->sector		= data->sector;

	if((counter & PRINTF_SUBBUF_MASK) == (PRINTF_SUBBUF_MASK))
    {
        HAL_UART_Transmit_DMA(&huart3, (uint8_t*)(param - PRINTF_SUBBUF_MASK), sizeof(FocParam_t) * PRINTF_SUBBUF_NUM);
    }
    param = &param_buff[++counter & PRINTF_TOTAL_MASK];
}

/* sensor */
/* three hall */
static bool sensor_init_cb(void *this)
{
	Sensor_t 	*pSensor = (Sensor_t *)this;
	if(pSensor->type == SENSOR_TYPE_HALL)
	{
		HAL_TIMEx_HallSensor_Start_IT((TIM_HandleTypeDef *)pSensor->priv);
		return true;
	}
	if(pSensor->type == SENSOR_TYPE_ABZ)
	{
		HAL_TIM_Encoder_Start((TIM_HandleTypeDef *)pSensor->priv, TIM_CHANNEL_ALL);
		return true;
	}
	return false;
}

/* ABZ encoder get encoder count. */
static uint16_t encoder_get_count(void *this)
{
	Sensor_t *pSensor = (Sensor_t *)this;
	TIM_HandleTypeDef *htim = (TIM_HandleTypeDef *)pSensor->priv;
	return __HAL_TIM_GET_COUNTER(htim);
}

static void encoder_set_count(void *this, uint16_t count)
{
	Sensor_t *pSensor = (Sensor_t *)this;
	TIM_HandleTypeDef *htim = (TIM_HandleTypeDef *)pSensor->priv;
	__HAL_TIM_SET_COUNTER(htim, count);
}

/* init */
FOC_t *motor_init(void *tim_priv, void *adc_priv, void *sensor_priv, Foc_type_t type, SensorParam_t *sensor_param)
{
	FOC_t *pFOC = (FOC_t*)malloc(sizeof(FOC_t));
	if(pFOC == NULL)
	{
		goto pFOC_malloc_error;
	}
	memset(pFOC, 0x00, sizeof(FOC_t));

	if(tim_priv != NULL)
	{
		PWM_t PWM_cfg = pwmOptDefault;
		PWM_cfg.priv = tim_priv;
		if(!Svpwm_register(pFOC, &PWM_cfg))
		{
			goto Svpwm_register_error;
		}
	}

	if(adc_priv != NULL)
	{
		ADC_t ADC_cfg = adcDefaultCfg;
		ADC_cfg.priv = adc_priv;
		if(!RsSamp_register(pFOC, &ADC_cfg, &RsLPFcDefaultCfg))
		{
			goto RsSamp_register_error;
		}
	}

	if(sensor_priv != NULL)
	{
		sensor_param->getCount = encoder_get_count;
		sensor_param->setCount = encoder_set_count;
		sensor_param->init_cb = sensor_init_cb;
		if(!Sensor_register(pFOC, sensor_priv, sensor_param))
		{
			goto Sensor_register_error;
		}
	}

	if(!PID_register(pFOC, &pidCtrlDefault))
	{
		goto PID_register_error;
	}

	if(!FOC_init(pFOC, foc_call_back, type))
	{
		goto FOC_init_error;
	}

	for(uint16_t cnt = 0; cnt < PRINTF_BUF_NUM * PRINTF_SUBBUF_NUM; cnt++)
    {
        param_buff[cnt] = default_param;
    }

	return pFOC;

FOC_init_error:
	Sensor_unregister(pFOC);
PID_register_error:
	PID_unregister(pFOC);
Sensor_register_error:
	RsSamp_unregister(pFOC);
RsSamp_register_error:
	Svpwm_unregister(pFOC);
Svpwm_register_error:
	free(pFOC);
pFOC_malloc_error:      
	return NULL;
}
