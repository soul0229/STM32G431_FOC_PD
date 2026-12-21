#include "FocCommon.h"

static void sensor_use_open(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    Sensor_t *pSensor   = pFOC->pSensor;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    if(!pSensor->getAngle(pSensor))
    {
        return;
    }

    pPidCtrl->pid[PID_TYPE_ID].out = 0.2f;
    pPidCtrl->pid[PID_TYPE_IQ].out = 0.0f;
}

static bool sensor_angle_ready(FOC_t *pFOC)
{
    Sensor_t *pSensor   = pFOC->pSensor;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    if(!pSensor->getAngle(pSensor))
    {
        if(pSensor->type == SENSOR_TYPE_HALL)
        {
            /* hall self learning: open loop voltage vector pulls the rotor along the forced angle */
            pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
            pPidCtrl->pid[PID_TYPE_IQ].out = 1.2f;
        }
        return false;
    }

    return true;
}

static void current_loop_calc(FOC_t *pFOC)
{
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    pFOC->ia = pRsSamp->currect[RESISTOR_U];
    pFOC->ib = pRsSamp->currect[RESISTOR_V];
    pFOC->ic = pRsSamp->currect[RESISTOR_W];

    pFOC->ClarkeTransform(pFOC);
    pFOC->ParkTransform(pFOC);

    pFOC->id = pFOC->id * pRsSamp->toAmpere;
    pFOC->iq = pFOC->iq * pRsSamp->toAmpere;

    pPidCtrl->calc(pPidCtrl, PID_TYPE_ID, pFOC->id);
    pPidCtrl->calc(pPidCtrl, PID_TYPE_IQ, pFOC->iq);
}

static void sensor_use_current_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp = pFOC->pRsSamp;

    if(pRsSamp)
    {
        if(!pRsSamp->getAmpere(pRsSamp))
        {
            return;
        }
    }
    if(!sensor_angle_ready(pFOC))
    {
        return;
    }

    current_loop_calc(pFOC);
}

static void sensor_use_speed_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    if(!pRsSamp->getAmpere(pRsSamp))
    {
        return;
    }
    if(!sensor_angle_ready(pFOC))
    {
        return;
    }

    /* speed loop output is the Iq target of the inner current loop */
    pPidCtrl->calc(pPidCtrl, PID_TYPE_SPEED, pFOC->speed);
    pFOC->tar[PID_TYPE_IQ] = pPidCtrl->pid[PID_TYPE_SPEED].out;

    current_loop_calc(pFOC);
}

static void sensor_less_open_force(void *this)
{
    FOC_t *pFOC         = (FOC_t *)this;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    pFOC->EAngle += 128;

    pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
    pPidCtrl->pid[PID_TYPE_IQ].out = 1.2f;
}

static void sensor_less_current_force(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    pFOC->EAngle += 64;

    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    if(pRsSamp)
    {
        if(!pRsSamp->getAmpere(pRsSamp))
        {
            return;
        }
    }

    pFOC->EAngle += 128;

    pFOC->ia = pRsSamp->currect[RESISTOR_U];
    pFOC->ib = pRsSamp->currect[RESISTOR_V];
    pFOC->ic = pRsSamp->currect[RESISTOR_W];

    pFOC->ClarkeTransform(pFOC);
    pFOC->ParkTransform(pFOC);

    pFOC->id = pFOC->id * pRsSamp->toAmpere;
    pFOC->iq = pFOC->iq * pRsSamp->toAmpere;

    pPidCtrl->calc(pPidCtrl, PID_TYPE_ID, pFOC->id);
    pPidCtrl->calc(pPidCtrl, PID_TYPE_IQ, pFOC->iq);
}


static void (*const pross_type[FOC_TYPE_MAX])(void *this) =
{
    [FOC_TYPE_SENUSE_OPEN]              = sensor_use_open,
    [FOC_TYPE_SENUSE_CURRENT]           = sensor_use_current_loop,
    [FOC_TYPE_SENUSE_SPEED]             = sensor_use_speed_loop,
    [FOC_TYPE_SENLESS_OPEN_FORCE]       = sensor_less_open_force,
    [FOC_TYPE_SENLESS_CURRENT_FORCE]    = sensor_less_current_force,
};


static void ClarkeTransform(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    pFOC->iAlpha = pFOC->ia;
    pFOC->iBeta = (pFOC->ia + 2.0f * pFOC->ib) * FLOAT_SQRT3_3;
}

static void ParkTransform(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    float sine, cosine;
    pFOC->sin_cos_65536(pFOC->EAngle, &sine, &cosine);
    pFOC->id = pFOC->iAlpha * cosine  + pFOC->iBeta * sine;
    pFOC->iq = -pFOC->iAlpha * sine  + pFOC->iBeta * cosine;
}

static void ParkAntiTransform(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    Svpwm_t *pSvpwm     = pFOC->pSvpwm;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;
    pid_t *pPid         = pPidCtrl->pid;

    float sine, cosine;
    pFOC->sin_cos_65536(pFOC->EAngle, &sine, &cosine);

    float modulus = pPid[PID_TYPE_ID].out * pPid[PID_TYPE_ID].out + pPid[PID_TYPE_IQ].out * pPid[PID_TYPE_IQ].out;
    if (modulus > pSvpwm->modulus_max) {
        float scale = pSvpwm->modulus_max / modulus;
        pPid[PID_TYPE_ID].out *= scale;
        pPid[PID_TYPE_IQ].out *= scale;
    }

    pSvpwm->u_alpha = pPid[PID_TYPE_ID].out * cosine - pPid[PID_TYPE_IQ].out * sine;
    pSvpwm->u_beta  = pPid[PID_TYPE_ID].out * sine + pPid[PID_TYPE_IQ].out * cosine;
}

static void MotorEnable(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    PWM_t *pPWM =  pFOC->pSvpwm->pPWM;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;

    pFOC->isEnable = pFOC->isEnable?false:true;
    if (pFOC->isEnable) {
        pPidCtrl->reset(pPidCtrl);
    }
    pPWM->enable(pPWM->priv, pFOC->isEnable);
}

static void CallBack(void *this)
{

}

static void FocProcess(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    if(pFOC == NULL)
    {
        return;
    }
    
    Svpwm_t *pSvpwm     = pFOC->pSvpwm;

    pFOC->FocType(pFOC);
    pFOC->ParkAntiTransform(pFOC);
    
    if(pSvpwm)
    {
        pSvpwm->sectorJudgment(pSvpwm);
        pSvpwm->vectorTime(pSvpwm);
        pSvpwm->generate(pSvpwm);
    }

    pFOC->callback(pFOC);
}

bool FOC_init(FOC_t *pFOC, cb_t *cb, Foc_type_t type)
{
    if(pFOC == NULL)
    {
        return false;
    }

    if(pFOC->sin_cos_65536 == NULL)
    {
        pFOC->sin_cos_65536 = sin_cos_65536;
    }

    if(pFOC->pSvpwm != NULL)
    {
        if(!pFOC->pSvpwm->init(pFOC->pSvpwm))
        {
            return false;
        }
    }

    if(pFOC->pRsSamp != NULL)
    {
        if(!pFOC->pRsSamp->init(pFOC->pRsSamp))
        {
            return false;
        }
    }

    if(pFOC->pSensor != NULL)
    {
        if(!pFOC->pSensor->init(pFOC->pSensor))
        {
            return false;
        }
    }

    if(pFOC->pPidCtrl != NULL)
    {
        if(!pFOC->pPidCtrl->init(pFOC->pPidCtrl))
        {
            return false;
        }
    }

    pFOC->Enable            = MotorEnable;
    pFOC->Process           = FocProcess;
    pFOC->ClarkeTransform   = ClarkeTransform;
    pFOC->ParkTransform     = ParkTransform;
    pFOC->ParkAntiTransform = ParkAntiTransform;
    pFOC->callback          = CallBack;
    pFOC->FocType           = pross_type[type];

    if(type == FOC_TYPE_SENUSE_OPEN)
    {
        pFOC->pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
        pFOC->pPidCtrl->pid[PID_TYPE_IQ].out = 0.2f;
    }

    if(cb)
    {
        pFOC->callback = cb;
    }

    return true;
}




