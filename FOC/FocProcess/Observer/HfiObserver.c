#include "FocCommon.h"
#include "HfiObserver.h"
#include <math.h>

#define PLL_LPF_FACTOR             (0.01f)
#define HPLL_KP                     (900.0f)
#define HPLL_KI                     (20.0f)
#define HFI_NSD_CURRENT             (1.0f)

typedef struct
{
    float       uin;
    uint8_t     nsd_flag;
    uint8_t     nsd_out;
    uint16_t    nsd_count;
    float       nsd_sum1;
    float       nsd_sum2;
    float       id_ref;
    float       id;
    float       id_last;
    float       id_base;
    float       iq;
    float       iq_last;
    float       iq_base;
    float       i_alpha;
    float       i_alpha_last;
    float       i_alpha_high;
    float       i_alpha_high_last;
    float       i_alpha_out;
    float       i_beta;
    float       i_beta_last;
    float       i_beta_high;
    float       i_beta_high_last;
    float       i_beta_out;
    int8_t      dir;
    float       kp;
    float       ki;
    float       i_part;
    float       we;
    float       we_lpf;
    uint16_t    angle;
} HfiObserver_t;

static void hfi_nsd(HfiObserver_t *p)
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

static void hfi_calc(void *priv, FOC_t *pFOC, ObserverIo_t *io)
{
    HfiObserver_t *p = (HfiObserver_t *)priv;

    p->id = pFOC->id;
    p->iq = pFOC->iq;
    p->i_alpha = pFOC->iAlpha * pFOC->pRsSamp->toAmpere;
    p->i_beta = pFOC->iBeta * pFOC->pRsSamp->toAmpere;

    if(p->nsd_flag == 0)
    {
        hfi_nsd(p);
    }

    p->id_base = (p->id + p->id_last) * 0.5f;
    p->iq_base = (p->iq + p->iq_last) * 0.5f;
    p->id_last = p->id;
    p->iq_last = p->iq;

    p->i_alpha_high_last = p->i_alpha_high;
    p->i_beta_high_last = p->i_beta_high;
    p->i_alpha_high = (p->i_alpha - p->i_alpha_last) * 0.5f;
    p->i_beta_high = (p->i_beta - p->i_beta_last) * 0.5f;
    p->i_alpha_last = p->i_alpha;
    p->i_beta_last = p->i_beta;

    if(p->dir == 0)
    {
        p->i_alpha_out = p->i_alpha_high - p->i_alpha_high_last;
        p->i_beta_out = p->i_beta_high - p->i_beta_high_last;
        p->dir = 1;
    }
    else
    {
        p->i_alpha_out = p->i_alpha_high_last - p->i_alpha_high;
        p->i_beta_out = p->i_beta_high_last - p->i_beta_high;
        p->dir = 0;
    }

    if(p->nsd_out == 1)
    {
        p->nsd_out = 0;
        p->angle += 32768;
    }

    float sin, cos;
    sin_cos_65536(p->angle, &sin, &cos);
    float error = cos * p->i_beta_out - sin * p->i_alpha_out;
    p->i_part += p->ki * error;
    p->we = p->kp * error + p->i_part;
    p->we_lpf = p->we * PLL_LPF_FACTOR + p->we_lpf * (1.0f - PLL_LPF_FACTOR);

    int32_t delta = (int32_t)(p->we / FOC_FREQ_HZ * 65536.0f / FLOAT_2PI);
    p->angle = (uint16_t)(p->angle + delta);

    pFOC->EAngle = p->angle;
    pFOC->speed = p->we_lpf * 60.0f / (FLOAT_2PI * (float)pFOC->polePairs);
    io->id_fb = p->id_base;
    io->iq_fb = p->iq_base;
    io->id_ref = p->nsd_flag ? 0.0f : p->id_ref;
    io->ud_inject = (p->dir == 1) ? p->uin : -p->uin;
    io->iq_ref = 0.0f;
    io->closed_loop = 1;
}

static void hfi_deinit(void *priv)
{
    free(priv);
}

static void *hfi_create(void)
{
    HfiObserver_t *p = (HfiObserver_t *)malloc(sizeof(HfiObserver_t));
    if(p == NULL)
    {
        return NULL;
    }
    memset(p, 0x00, sizeof(HfiObserver_t));
    p->uin = HFI_UIN_DEFAULT;
    p->kp = HPLL_KP;
    p->ki = HPLL_KI;
    return p;
}

OBSERVER_FUNC(hfi_observer) =
{
    .type   = OBSERVER_TYPE_HFI,
    .create = hfi_create,
    .calc   = hfi_calc,
    .deinit = hfi_deinit,
};
