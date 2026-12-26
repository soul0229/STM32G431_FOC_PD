#include "FocCommon.h"

static void sensorless_hfi_speed_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;
    Hfi_t *hfi          = &pFOC->hfi;
    Pll_t *hpll         = &pFOC->hpll;

    pFOC->ia = pRsSamp->currect[RESISTOR_U];
    pFOC->ib = pRsSamp->currect[RESISTOR_V];
    pFOC->ic = pRsSamp->currect[RESISTOR_W];

    pFOC->ClarkeTransform(pFOC);
    pFOC->ParkTransform(pFOC);
    pFOC->id = pFOC->id * pRsSamp->toAmpere;
    pFOC->iq = pFOC->iq * pRsSamp->toAmpere;

    hfi->id = pFOC->id;
    hfi->iq = pFOC->iq;
    hfi->i_alpha = pFOC->iAlpha * pRsSamp->toAmpere;
    hfi->i_beta  = pFOC->iBeta  * pRsSamp->toAmpere;
    Hfi_Calc(hfi);

    if(hfi->nsd_flag == 0)
    {
        pFOC->tar[PID_TYPE_ID] = hfi->id_ref;
    }
    else
    {
        pFOC->tar[PID_TYPE_ID] = 0.0f;
    }

    if(hfi->nsd_out == 1)
    {
        hfi->nsd_out = 0;
        hpll->angle += 32768;
    }

    hpll->ain = hfi->i_beta_out;
    hpll->bin = -hfi->i_alpha_out;
    hpll->dir = 1;
    Pll_Calc(hpll);

    pFOC->EAngle = hpll->angle;
    pFOC->speed = hpll->we_lpf * 60.0f / (FLOAT_2PI * pFOC->polePairs);

    pPidCtrl->calc(pPidCtrl, PID_TYPE_SPEED, pFOC->speed);
    pFOC->tar[PID_TYPE_IQ] = pPidCtrl->pid[PID_TYPE_SPEED].out;

    pPidCtrl->calc(pPidCtrl, PID_TYPE_ID, hfi->id_base);
    pPidCtrl->calc(pPidCtrl, PID_TYPE_IQ, hfi->iq_base);
    pFOC->id = hfi->id_base;
    pFOC->iq = hfi->iq_base;

    if(hfi->dir == 1)
    {
        pPidCtrl->pid[PID_TYPE_ID].out += hfi->uin;
    }
    else
    {
        pPidCtrl->pid[PID_TYPE_ID].out -= hfi->uin;
    }
}

FOC_FUNC(sensorless_hfi_speed_loop) =
{
    .type       = FOC_TYPE_SENLESS_HFI_SPEED,
    .process    = sensorless_hfi_speed_loop,
};
