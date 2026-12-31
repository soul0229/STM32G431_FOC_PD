#include "FocCommon.h"
#include "SmoObserver.h"
#include <math.h>

typedef struct
{
    float       rs;
    float       ld;
    float       i_alpha_est;
    float       i_beta_est;
    float       e_alpha_lpf;
    float       e_beta_lpf;

    float       kp;
    float       ki;
    float       i_part;
    float       we;
    float       we_lpf;
    uint16_t    angle;

    uint8_t     closed_loop;
    uint16_t    check_cnt;
} SmoObserver_t;

static void smo_calc(void *priv, FOC_t *pFOC, ObserverIo_t *io)
{
    SmoObserver_t *p = (SmoObserver_t *)priv;
    const float ts = 1.0f / FOC_FREQ_HZ;
    float i_alpha = pFOC->iAlpha * pFOC->pRsSamp->toAmpere;
    float i_beta  = pFOC->iBeta  * pFOC->pRsSamp->toAmpere;

    p->i_alpha_est += ts * (-p->rs / p->ld * p->i_alpha_est + (pFOC->pSvpwm->u_alpha - p->e_alpha_lpf) / p->ld);
    p->i_beta_est  += ts * (-p->rs / p->ld * p->i_beta_est  + (pFOC->pSvpwm->u_beta  - p->e_beta_lpf)  / p->ld);

    float gain = pFOC->pSvpwm->pPWM->udc * FLOAT_SQRT3_3;

    float err_alpha = p->i_alpha_est - i_alpha;
    float e_alpha;
    if(err_alpha > SMO_BOUNDARY)
    {
        e_alpha = gain;
    }
    else if(err_alpha < -SMO_BOUNDARY)
    {
        e_alpha = -gain;
    }
    else
    {
        e_alpha = gain * err_alpha;
    }

    float err_beta = p->i_beta_est - i_beta;
    float e_beta;
    if(err_beta > SMO_BOUNDARY)
    {
        e_beta = gain;
    }
    else if(err_beta < -SMO_BOUNDARY)
    {
        e_beta = -gain;
    }
    else
    {
        e_beta = gain * err_beta;
    }

    p->e_alpha_lpf = e_alpha * SMO_LPF_FACTOR + p->e_alpha_lpf * (1.0f - SMO_LPF_FACTOR);
    p->e_beta_lpf  = e_beta  * SMO_LPF_FACTOR + p->e_beta_lpf  * (1.0f - SMO_LPF_FACTOR);

    float sin, cos;
    sin_cos_65536(p->angle, &sin, &cos);
    float dir = (pFOC->tar[PID_TYPE_SPEED] < 0.0f) ? 1.0f : -1.0f;
    float error = dir * (cos * p->e_alpha_lpf + sin * p->e_beta_lpf);
    p->i_part += p->ki * error;
    p->we = p->kp * error + p->i_part;
    p->we_lpf = p->we * PLL_LPF_FACTOR + p->we_lpf * (1.0f - PLL_LPF_FACTOR);

    int32_t delta = (int32_t)(p->we / FOC_FREQ_HZ * 65536.0f / FLOAT_2PI);
    p->angle = (uint16_t)(p->angle + delta);

    float speed = p->we_lpf * 60.0f / (FLOAT_2PI * (float)pFOC->polePairs);

    io->id_fb = pFOC->id;
    io->iq_fb = pFOC->iq;
    io->id_ref = 0.0f;
    io->ud_inject = 0.0f;
    io->iq_ref = 0.0f;

    if(io->free_run)
    {
        p->closed_loop = 1;
        p->check_cnt = 0;
    }

    if(!p->closed_loop)
    {
        if(fabsf(pFOC->tar[PID_TYPE_SPEED]) < SMO_OPEN_LOOP_MIN_TARGET)
        {
            pFOC->speed = 0.0f;
            io->closed_loop = 0;
            return;
        }

        uint16_t eangle = pFOC->EAngle;
        if(pFOC->tar[PID_TYPE_SPEED] < 0.0f)
        {
            eangle -= SMO_OPEN_LOOP_STEP;
        }
        else
        {
            eangle += SMO_OPEN_LOOP_STEP;
        }

        pFOC->EAngle = eangle;
        pFOC->speed = speed;
        io->closed_loop = 0;
        io->iq_ref = (pFOC->tar[PID_TYPE_SPEED] < 0.0f) ? -SMO_OPEN_LOOP_CURRENT : SMO_OPEN_LOOP_CURRENT;

        int16_t angle_err = (int16_t)(eangle - p->angle);
        if((fabsf((float)angle_err) < (float)SMO_ANGLE_ERR_LIMIT)
           && (fabsf(speed) > SMO_SWITCH_SPEED_RPM))
        {
            p->check_cnt++;
        }
        else if(p->check_cnt > 0)
        {
            p->check_cnt--;
        }

        if(p->check_cnt > SMO_CHECK_CNT)
        {
            p->closed_loop = 1;
            p->check_cnt = 0;
            pFOC->EAngle = p->angle;
            io->closed_loop = 1;
            io->iq_ref = 0.0f;
        }
    }
    else
    {
        pFOC->EAngle = p->angle;
        pFOC->speed = speed;
        io->closed_loop = 1;
    }
}

static void smo_deinit(void *priv)
{
    free(priv);
}

static void *smo_create(void)
{
    SmoObserver_t *p = (SmoObserver_t *)malloc(sizeof(SmoObserver_t));
    if(p == NULL)
    {
        return NULL;
    }
    memset(p, 0x00, sizeof(SmoObserver_t));
    p->rs = SMO_RS_DEFAULT;
    p->ld = SMO_LD_DEFAULT;
    p->kp = SPLL_KP;
    p->ki = SPLL_KI;
    return p;
}

OBSERVER_FUNC(smo_observer) =
{
    .type   = OBSERVER_TYPE_SMO,
    .create = smo_create,
    .calc   = smo_calc,
    .deinit = smo_deinit,
};
