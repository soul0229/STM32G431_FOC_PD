#include "FocProcessCommon.h"

bool foc_sensor_angle_ready(FOC_t *pFOC)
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

void foc_current_loop_calc(FOC_t *pFOC)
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
