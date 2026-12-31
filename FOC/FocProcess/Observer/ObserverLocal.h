#ifndef __OBSERVER_LOCAL_H__
#define __OBSERVER_LOCAL_H__

extern const ObserverOpts_t __observer_start[];
extern const ObserverOpts_t __observer_end[];

static inline const ObserverOpts_t *Observer_find(ObserverType_t type)
{
    uint32_t count = ((uint32_t)__observer_end - (uint32_t)__observer_start) / sizeof(ObserverOpts_t);
    for(uint32_t i = 0; i < count; i++)
    {
        if(__observer_start[i].type == type)
        {
            return &__observer_start[i];
        }
    }
    return NULL;
}

static inline void Observer_calc(FOC_t *pFOC, ObserverIo_t *io)
{
    Observer_t *pObserver = (Observer_t *)pFOC->FocOpts.priv;
    pObserver->opts->calc(pObserver->priv, pFOC, io);
}


#endif
