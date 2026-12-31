#include "FocCommon.h"

extern const FocOpts_t __foc_start[];
extern const FocOpts_t __foc_end[];

static const FocOpts_t *foc_opts_find(Foc_type_t type)
{
    uint32_t count = ((uint32_t)__foc_end - (uint32_t)__foc_start) / sizeof(FocOpts_t);
    for(uint32_t i = 0; i < count; i++)
    {
        if(__foc_start[i].type == type)
        {
            return &__foc_start[i];
        }
    }
    return NULL;
}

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
    if(this == NULL)
    {
        return;
    }

    FOC_t *pFOC = (FOC_t *)this;
    Svpwm_t *pSvpwm     = pFOC->pSvpwm;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;


    if(!pRsSamp->getAmpere(pRsSamp))
    {
        return;
    }

    pFOC->FocOpts.process(pFOC);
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

    const FocOpts_t *pOpts = foc_opts_find(type);
    if(pOpts == NULL)
    {
        return false;
    }

    pFOC->polePairs = pFOC->pSensor ? pFOC->pSensor->param->polePairs : FOC_DEFAULT_POLE_PAIRS;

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
    pFOC->FocOpts           = *pOpts;

    if(pFOC->FocOpts.init)
    {
        if(!pFOC->FocOpts.init(pFOC))
        {
            return false;
        }
    }

    if(cb)
    {
        pFOC->callback = cb;
    }

    return true;
}
