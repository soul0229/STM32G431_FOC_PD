#include "FocCommon.h"
#include "Identify.h"
#include <math.h>

#define IDENTIFY_VOLTAGE_STEP       (0.0001f)
#define IDENTIFY_SETTLE_CNT         (4000u)
#define IDENTIFY_SAMPLE_CNT         (100u)
#define IDENTIFY_LS_REPEAT          (100u)

static Identify_t identify;

static void identify_finish(void)
{
    Identify_t *p = &identify;

    p->state = IDENTIFY_DONE;
    p->end_flag = 1;
    p->ud = 0.0f;
    p->flag = 0;
}

static void identify_init(void)
{
    memset(&identify, 0x00, sizeof(Identify_t));
    identify.state = IDENTIFY_RESISTANCE;
    identify.cur_max = IDENTIFY_CUR_MAX_DEFAULT;
}

static void identify_calc(FOC_t *pFOC)
{
    Identify_t *p = &identify;
    PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;
    RsSamp_t *pRsSamp = pFOC->pRsSamp;
    Sensor_t *pSensor = pFOC->pSensor;

    float iu = fabsf((float)pRsSamp->currect[RESISTOR_U] * pRsSamp->toAmpere);

    pPidCtrl->pid[PID_TYPE_IQ].out = 0.0f;

    if(p->end_flag)
    {
        pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
        pFOC->EAngle = 0;
        return;
    }

    if(p->state == IDENTIFY_RESISTANCE)
    {
        pFOC->EAngle = 0;

        if(p->flag == 0)
        {
            p->ud = 0.0f;
            p->count = 0;
            p->wait_tim = 0;
            p->flag = 1;
        }
        else if(p->flag == 1)
        {
            float target = p->count ? p->cur_max : 0.6f * p->cur_max;
            if(iu >= target)
            {
                p->wait_tim = 0;
                p->flag = 2;
            }
            else
            {
                p->ud += IDENTIFY_VOLTAGE_STEP;
                p->voltage_set[p->count] = p->ud;
            }
        }
        else
        {
            p->wait_tim++;
            if(p->wait_tim > IDENTIFY_SETTLE_CNT)
            {
                p->cur_sum += iu;
            }
            if(p->wait_tim >= IDENTIFY_SETTLE_CNT + IDENTIFY_SAMPLE_CNT)
            {
                p->cur_avg[p->count] = p->cur_sum / (float)IDENTIFY_SAMPLE_CNT;
                p->cur_sum = 0.0f;
                p->wait_tim = 0;
                if(++p->count >= 2)
                {
                    p->rs = (p->voltage_set[1] - p->voltage_set[0])
                          / (p->cur_avg[1] - p->cur_avg[0]);
                    p->count = 0;
                    p->flag = 0;
                    p->state = IDENTIFY_INDUCTANCE;
                }
                else
                {
                    p->flag = 1;
                }
            }
        }
        pPidCtrl->pid[PID_TYPE_ID].out = p->ud;
        return;
    }

    if(p->state == IDENTIFY_INDUCTANCE)
    {
        pFOC->EAngle = 0;

        if(p->flag == 0)
        {
            p->ud = 0.0f;
            if(iu < 0.05f)
            {
                p->flag = 1;
                p->wait_tim = 0;
            }
        }
        else
        {
            p->ud = p->voltage_set[1];
            p->wait_tim++;
            if(iu >= p->cur_avg[1] * 0.95f)
            {
                p->ls_sum += p->rs * ((float)p->wait_tim / FOC_FREQ_HZ) / 2.9957f;
                p->wait_tim = 0;
                p->ud = 0.0f;
                p->flag = 0;
                if(++p->count >= IDENTIFY_LS_REPEAT)
                {
                    p->ls = p->ls_sum / (float)IDENTIFY_LS_REPEAT;
                    p->ld = p->ls;
                    p->lq = p->ls;
                    p->ls_sum = 0.0f;
                    p->count = 0;
                    if(pSensor && pSensor->param->getCount)
                    {
                        p->state = IDENTIFY_ENCODER_ALIGN;
                    }
                    else
                    {
                        identify_finish();
                    }
                }
            }
        }
        pPidCtrl->pid[PID_TYPE_ID].out = p->ud;
        return;
    }

    if(p->state == IDENTIFY_ENCODER_ALIGN)
    {
        pFOC->EAngle = (p->flag < 2) ? 16384 : 0;

        if((p->flag == 0) || (p->flag == 2))
        {
            p->ud += IDENTIFY_VOLTAGE_STEP;
            if(p->ud >= p->voltage_set[1])
            {
                p->ud = p->voltage_set[1];
                p->wait_tim = 0;
                p->flag++;
            }
        }
        else
        {
            p->ud = p->voltage_set[1];
            p->wait_tim++;
            if(p->wait_tim > IDENTIFY_SETTLE_CNT)
            {
                if(p->flag == 1)
                {
                    p->calib_cnt = pSensor->param->getCount(pSensor);
                    p->ud = 0.0f;
                    p->wait_tim = 0;
                    p->flag = 2;
                }
                else
                {
                    uint16_t cnt = pSensor->param->getCount(pSensor);
                    p->calib_delta = (int16_t)(cnt - p->calib_cnt);
                    p->calib_dir = (p->calib_delta > 0) ? 1 : ((p->calib_delta < 0) ? -1 : 0);
                    if(p->calib_dir)
                    {
                        pSensor->param->setCount(pSensor, 0);
                    }
                    identify_finish();
                }
            }
        }
        pPidCtrl->pid[PID_TYPE_ID].out = p->ud;
        return;
    }

    pPidCtrl->pid[PID_TYPE_ID].out = 0.0f;
    pFOC->EAngle = 0;
}

static void identify_process(void *this)
{
    if(identify.cur_max == 0.0f)
    {
        identify_init();
    }
    identify_calc((FOC_t *)this);
}

FOC_FUNC(identify) =
{
    .type       = FOC_TYPE_IDENTIFY,
    .process    = identify_process,
};
