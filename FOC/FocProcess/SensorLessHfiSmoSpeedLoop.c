#include "FocCommon.h"
#include <math.h>

#define HYBRID_HFI_TO_SMO_SPEED     80.0f
#define HYBRID_SMO_TO_HFI_SPEED     40.0f
#define HYBRID_ANGLE_ERR_LIMIT      3277
#define HYBRID_CHECK_CNT            100

static void sensorless_hfi_smo_speed_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;
    Smo_t *smo          = &pFOC->smo;
    Pll_t *pll          = &pFOC->pll;
    Hfi_t *hfi          = &pFOC->hfi;
    Pll_t *hpll         = &pFOC->hpll;
    HfiSmo_t *hybrid    = &pFOC->hybrid;

    pFOC->ia = pRsSamp->currect[RESISTOR_U];
    pFOC->ib = pRsSamp->currect[RESISTOR_V];
    pFOC->ic = pRsSamp->currect[RESISTOR_W];
    pFOC->ClarkeTransform(pFOC);

    float i_alpha = pFOC->iAlpha * pRsSamp->toAmpere;
    float i_beta  = pFOC->iBeta  * pRsSamp->toAmpere;

    /* SMO observer */
    smo->i_alpha = i_alpha;
    smo->i_beta  = i_beta;
    smo->u_alpha = pFOC->pSvpwm->u_alpha;
    smo->u_beta  = pFOC->pSvpwm->u_beta;
    smo->gain    = pFOC->pSvpwm->pPWM->udc * FLOAT_SQRT3_3;
    Smo_Calc(smo);

    float target = pFOC->tar[PID_TYPE_SPEED];
    pll->ain = smo->e_alpha_lpf;
    pll->bin = smo->e_beta_lpf;
    pll->dir = (target < 0.0f) ? 1 : -1;
    Pll_Calc(pll);
    float smo_speed = pll->we_lpf * 60.0f / (FLOAT_2PI * pFOC->polePairs);

    /* current in the previously estimated frame */
    pFOC->ParkTransform(pFOC);
    pFOC->id = pFOC->id * pRsSamp->toAmpere;
    pFOC->iq = pFOC->iq * pRsSamp->toAmpere;

    /* HFI observer */
    hfi->id = pFOC->id;
    hfi->iq = pFOC->iq;
    hfi->i_alpha = i_alpha;
    hfi->i_beta  = i_beta;
    Hfi_Calc(hfi);

    if(hfi->nsd_out == 1)
    {
        hfi->nsd_out = 0;
        hpll->angle += 32768;
    }

    hpll->ain = hfi->i_beta_out;
    hpll->bin = -hfi->i_alpha_out;
    hpll->dir = 1;
    Pll_Calc(hpll);
    float hfi_speed = hpll->we_lpf * 60.0f / (FLOAT_2PI * pFOC->polePairs);

    /* HFI at low speed, SMO at medium/high speed */
    if(hybrid->use_hfi)
    {
        int16_t angle_err = (int16_t)(hpll->angle - pll->angle);
        if((fabsf(smo_speed) > HYBRID_HFI_TO_SMO_SPEED)
           && (angle_err > -HYBRID_ANGLE_ERR_LIMIT) && (angle_err < HYBRID_ANGLE_ERR_LIMIT))
        {
            hybrid->check_cnt++;
        }
        else if(hybrid->check_cnt > 0)
        {
            hybrid->check_cnt--;
        }

        if(hybrid->check_cnt > HYBRID_CHECK_CNT)
        {
            hybrid->use_hfi = 0;
            hybrid->check_cnt = 0;
        }
    }
    else
    {
        if(fabsf(smo_speed) < HYBRID_SMO_TO_HFI_SPEED)
        {
            hybrid->use_hfi = 1;
            hybrid->check_cnt = 0;
        }
    }

    if(hybrid->use_hfi)
    {
        pFOC->EAngle = hpll->angle;
        pFOC->speed = hfi_speed;
    }
    else
    {
        pFOC->EAngle = pll->angle;
        pFOC->speed = smo_speed;
    }

    pPidCtrl->calc(pPidCtrl, PID_TYPE_SPEED, pFOC->speed);
    pFOC->tar[PID_TYPE_IQ] = pPidCtrl->pid[PID_TYPE_SPEED].out;

    if(hybrid->use_hfi && hfi->nsd_flag == 0)
    {
        pFOC->tar[PID_TYPE_ID] = hfi->id_ref;
    }
    else
    {
        pFOC->tar[PID_TYPE_ID] = 0.0f;
    }

    float id_fb = hybrid->use_hfi ? hfi->id_base : pFOC->id;
    float iq_fb = hybrid->use_hfi ? hfi->iq_base : pFOC->iq;

    pPidCtrl->calc(pPidCtrl, PID_TYPE_ID, id_fb);
    pPidCtrl->calc(pPidCtrl, PID_TYPE_IQ, iq_fb);
    pFOC->id = id_fb;
    pFOC->iq = iq_fb;

    if(hybrid->use_hfi)
    {
        if(hfi->dir == 1)
        {
            pPidCtrl->pid[PID_TYPE_ID].out += hfi->uin;
        }
        else
        {
            pPidCtrl->pid[PID_TYPE_ID].out -= hfi->uin;
        }
    }
}

FOC_FUNC(sensorless_hfi_smo_speed_loop) =
{
    .type       = FOC_TYPE_SENLESS_HFI_SMO_SPEED,
    .process    = sensorless_hfi_smo_speed_loop,
};
