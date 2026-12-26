#include "FocCommon.h"
#include "Observer.h"

#define SMO_LPF_FACTOR          (0.1f)
#define SMO_BOUNDARY            (1.0f)

#define SPLL_KP                 (1200.0f)
#define SPLL_KI                 (100.0f)
#define HPLL_KP                 (900.0f)
#define HPLL_KI                 (20.0f)
#define PLL_LPF_FACTOR          (0.01f)

#define HFI_NSD_CURRENT         (1.0f)
#define HFI_NSD_WAIT            (10400u)
#define HFI_NSD_STEP            (200u)
#define HFI_NSD_SAMPLE          (10u)

void Observer_init(FOC_t *pFOC)
{
    memset(&pFOC->smo, 0x00, sizeof(Smo_t));
    pFOC->smo.rs = SMO_RS_DEFAULT;
    pFOC->smo.ld = SMO_LD_DEFAULT;

    memset(&pFOC->pll, 0x00, sizeof(Pll_t));
    pFOC->pll.dir = -1;
    pFOC->pll.kp = SPLL_KP;
    pFOC->pll.ki = SPLL_KI;

    memset(&pFOC->hpll, 0x00, sizeof(Pll_t));
    pFOC->hpll.dir = 1;
    pFOC->hpll.kp = HPLL_KP;
    pFOC->hpll.ki = HPLL_KI;

    memset(&pFOC->hfi, 0x00, sizeof(Hfi_t));
    pFOC->hfi.uin = HFI_UIN_DEFAULT;

    memset(&pFOC->hybrid, 0x00, sizeof(HfiSmo_t));
    pFOC->hybrid.use_hfi = 1;

    pFOC->polePairs = pFOC->pSensor ? pFOC->pSensor->param->polePairs : FOC_DEFAULT_POLE_PAIRS;
}

void Smo_Calc(Smo_t *p)
{
    const float ts = 1.0f / FOC_FREQ_HZ;

    p->i_alpha_est += ts * (-p->rs / p->ld * p->i_alpha_est + (p->u_alpha - p->e_alpha_lpf) / p->ld);
    p->i_beta_est  += ts * (-p->rs / p->ld * p->i_beta_est  + (p->u_beta  - p->e_beta_lpf)  / p->ld);

    float err_alpha = p->i_alpha_est - p->i_alpha;
    float e_alpha;
    if(err_alpha > SMO_BOUNDARY)
    {
        e_alpha = p->gain;
    }
    else if(err_alpha < -SMO_BOUNDARY)
    {
        e_alpha = -p->gain;
    }
    else
    {
        e_alpha = p->gain * err_alpha;
    }

    float err_beta = p->i_beta_est - p->i_beta;
    float e_beta;
    if(err_beta > SMO_BOUNDARY)
    {
        e_beta = p->gain;
    }
    else if(err_beta < -SMO_BOUNDARY)
    {
        e_beta = -p->gain;
    }
    else
    {
        e_beta = p->gain * err_beta;
    }

    p->e_alpha_lpf = e_alpha * SMO_LPF_FACTOR + p->e_alpha_lpf * (1.0f - SMO_LPF_FACTOR);
    p->e_beta_lpf  = e_beta  * SMO_LPF_FACTOR + p->e_beta_lpf  * (1.0f - SMO_LPF_FACTOR);
}

void Pll_Calc(Pll_t *p)
{
    float sin, cos;
    sin_cos_65536(p->angle, &sin, &cos);

    float error = p->dir * (cos * p->ain + sin * p->bin);
    p->i_part += p->ki * error;
    p->we = p->kp * error + p->i_part;
    p->we_lpf = p->we * PLL_LPF_FACTOR + p->we_lpf * (1.0f - PLL_LPF_FACTOR);

    int32_t delta = (int32_t)(p->we / FOC_FREQ_HZ * 65536.0f / FLOAT_2PI);
    p->angle = (uint16_t)(p->angle + delta);
}

void Hfi_Calc(Hfi_t *p)
{
    if(p->nsd_flag == 0)
    {
        p->nsd_count++;

        float id_high = p->id - p->id_last;
        if(id_high < 0)
        {
            id_high = -id_high;
        }
        id_high *= 0.5f;

        uint16_t c = p->nsd_count;
        uint16_t t1 = HFI_NSD_WAIT;
        uint16_t t2 = t1 + HFI_NSD_STEP;
        uint16_t t3 = t2 + HFI_NSD_SAMPLE;
        uint16_t t4 = t3 + HFI_NSD_STEP;
        uint16_t t5 = t4 + HFI_NSD_STEP;
        uint16_t t6 = t5 + HFI_NSD_SAMPLE;
        uint16_t t7 = t6 + 1u;
        uint16_t t8 = t7 + 1u;

        if(c < t1)
        {
            p->id_ref = 0.0f;
        }
        else if(c < t2)
        {
            p->id_ref = HFI_NSD_CURRENT;
        }
        else if(c < t3)
        {
            p->id_ref = HFI_NSD_CURRENT;
            p->nsd_sum1 += id_high;
        }
        else if(c < t4)
        {
            p->id_ref = 0.0f;
        }
        else if(c < t5)
        {
            p->id_ref = -HFI_NSD_CURRENT;
        }
        else if(c < t6)
        {
            p->id_ref = -HFI_NSD_CURRENT;
            p->nsd_sum2 += id_high;
        }
        else if(c < t7)
        {
            p->id_ref = 0.0f;
        }
        else if(c < t8)
        {
            p->id_ref = 0.0f;
            p->nsd_flag = 1;
            p->nsd_count = 0;
            p->nsd_out = (p->nsd_sum2 > p->nsd_sum1) ? 1 : 0;
        }
    }

    p->id_base = (p->id + p->id_last) * 0.5f;
    p->iq_base = (p->iq + p->iq_last) * 0.5f;
    p->id_last = p->id;
    p->iq_last = p->iq;

    p->i_alpha_high_last = p->i_alpha_high;
    p->i_beta_high_last  = p->i_beta_high;
    p->i_alpha_high = (p->i_alpha - p->i_alpha_last) * 0.5f;
    p->i_beta_high  = (p->i_beta  - p->i_beta_last)  * 0.5f;
    p->i_alpha_last = p->i_alpha;
    p->i_beta_last  = p->i_beta;

    if(p->dir == 0)
    {
        p->i_alpha_out = p->i_alpha_high - p->i_alpha_high_last;
        p->i_beta_out  = p->i_beta_high  - p->i_beta_high_last;
        p->dir = 1;
    }
    else
    {
        p->i_alpha_out = p->i_alpha_high_last - p->i_alpha_high;
        p->i_beta_out  = p->i_beta_high_last  - p->i_beta_high;
        p->dir = 0;
    }
}
