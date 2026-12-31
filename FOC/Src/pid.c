#include "FocCommon.h"

bool PID_register(FOC_t *pFOC, const PidCtrl_t *pPidCtrl)
{
    if (pFOC == NULL || pPidCtrl == NULL) 
    {
        return false;
    }

    if(pPidCtrl->init == NULL || pPidCtrl->reset == NULL || \
        pPidCtrl->calc[PID_TYPE_ID] == NULL || pPidCtrl->calc[PID_TYPE_IQ] == NULL)
    {
        return false;
    }

    pFOC->pPidCtrl = (PidCtrl_t*)malloc(sizeof(PidCtrl_t));
    if(pFOC->pPidCtrl == NULL)
    {
        return false;
    }

    *pFOC->pPidCtrl = *pPidCtrl;
    pFOC->pPidCtrl->parent = pFOC;

    return true;
}


bool PID_unregister(FOC_t *pFOC)
{
    if (pFOC == NULL) 
    {
        return false;
    }

    if(pFOC->pPidCtrl)
    {
        PidCtrl_t *pPidCtrl = pFOC->pPidCtrl;
        if(pPidCtrl->priv_data)
        {
            free(pPidCtrl->priv_data);
            pPidCtrl->priv_data = NULL;
        }
        free(pFOC->pPidCtrl);
        pFOC->pPidCtrl = NULL;
    }

    return true;
}

