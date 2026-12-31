#include "FocCommon.h"

bool Observer_register(FOC_t *pFOC, const ObserverOpts_t *opts, void *priv)
{
    Observer_t *pObserver = (Observer_t *)malloc(sizeof(Observer_t));
    if(pObserver == NULL)
    {
        return false;
    }

    pObserver->opts = opts;
    pObserver->priv = priv;
    pObserver->parent = pFOC;
    pFOC->FocOpts.priv = pObserver;
    return true;
}

void Observer_unregister(FOC_t *pFOC)
{
    Observer_t *pObserver = (Observer_t *)pFOC->FocOpts.priv;

    if(pObserver)
    {
        if(pObserver->opts->deinit)
        {
            pObserver->opts->deinit(pObserver->priv);
        }
        free(pObserver);
        pFOC->FocOpts.priv = NULL;
    }
}
