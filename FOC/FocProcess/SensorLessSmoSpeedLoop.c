#include "FocCommon.h"
#include <math.h>

#define SMO_OPEN_LOOP_STEP          ((uint16_t)64)
#define SMO_OPEN_LOOP_CURRENT       0.6f
#define SMO_OPEN_LOOP_MIN_TARGET    5.0f
#define SMO_SWITCH_SPEED_RPM        50.0f
#define SMO_ANGLE_ERR_LIMIT         3277
#define SMO_CHECK_CNT               40

static void sensorless_smo_speed_loop(void *this)
{
    FOC_t *pFOC = (FOC_t *)this;
    RsSamp_t *pRsSamp   = pFOC->pRsSamp;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;
    Smo_t *smo          = &pFOC->smo;
    Pll_t *pll          = &pFOC->pll;

    pFOC->ia = pRsSamp->currect[RESISTOR_U];
    pFOC->ib = pRsSamp->currect[RESISTOR_V];
    pFOC->ic = pRsSamp->currect[RESISTOR_W];
    pFOC->ClarkeTransform(pFOC);

    smo->i_alpha = pFOC->iAlpha * pRsSamp->toAmpere;
    smo->i_beta  = pFOC->iBeta  * pRsSamp->toAmpere;
    smo->u_alpha = pFOC->pSvpwm->u_alpha;
    smo->u_beta  = pFOC->pSvpwm->u_beta;
    smo->gain    = pFOC->pSvpwm->pPWM->udc * FLOAT_SQRT3_3;
    Smo_Calc(smo);

    float target = pFOC->tar[PID_TYPE_SPEED];
    pll->ain = smo->e_alpha_lpf;
    pll->bin = smo->e_beta_lpf;
    pll->dir = (target < 0.0f) ? 1 : -1;
    Pll_Calc(pll);

    if(!smo->closed_loop)
    {
        /* open loop current drag until SMO/PLL converges */
        if(fabsf(target) < SMO_OPEN_LOOP_MIN_TARGET)
        {
            pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
            pPidCtrl->pid[PID_TYPE_IQ].out = 0.0f;
            pFOC->speed = 0.0f;
            return;
        }

        if(target < 0.0f)
        {
            pFOC->EAngle -= SMO_OPEN_LOOP_STEP;
        }
        else
        {
            pFOC->EAngle += SMO_OPEN_LOOP_STEP;
        }

        pFOC->tar[PID_TYPE_ID] = 0.0f;
        pFOC->tar[PID_TYPE_IQ] = (target < 0.0f) ? -SMO_OPEN_LOOP_CURRENT : SMO_OPEN_LOOP_CURRENT;
        pFOC->speed = pll->we_lpf * 60.0f / (FLOAT_2PI * pFOC->polePairs);

        int16_t angle_err = (int16_t)(pFOC->EAngle - pll->angle);
        if((angle_err > -SMO_ANGLE_ERR_LIMIT) && (angle_err < SMO_ANGLE_ERR_LIMIT)
           && (fabsf(pFOC->speed) > SMO_SWITCH_SPEED_RPM))
        {
            smo->check_cnt++;
        }
        else if(smo->check_cnt > 0)
        {
            smo->check_cnt--;
        }

        if(smo->check_cnt > SMO_CHECK_CNT)
        {
            smo->closed_loop = 1;
            smo->check_cnt	= 0;
            pFOC->EAngle 	= pll->angle;
        }
    }
    else
    {
        pFOC->EAngle = pll->angle;
        pFOC->speed = pll->we_lpf * 60.0f / (FLOAT_2PI * pFOC->polePairs);

        pPidCtrl->calc(pPidCtrl, PID_TYPE_SPEED, pFOC->speed);
        pFOC->tar[PID_TYPE_ID] = 0.0f;
        pFOC->tar[PID_TYPE_IQ] = pPidCtrl->pid[PID_TYPE_SPEED].out;
    }

    pFOC->ParkTransform(pFOC);
    pFOC->id = pFOC->id * pRsSamp->toAmpere;
    pFOC->iq = pFOC->iq * pRsSamp->toAmpere;

    pPidCtrl->calc(pPidCtrl, PID_TYPE_ID, pFOC->id);
    pPidCtrl->calc(pPidCtrl, PID_TYPE_IQ, pFOC->iq);
}

FOC_FUNC(sensorless_smo_speed_loop) =
{
    .type       = FOC_TYPE_SENLESS_SMO_SPEED,
    .process    = sensorless_smo_speed_loop,
};
