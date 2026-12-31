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
    pObserver->opts->calc(pObserver->priv, io);
}

static inline void Observer_GetIo(FOC_t *pFOC, ObserverIo_t *io)
{
    RsSamp_t *pRsSamp = pFOC->pRsSamp;

    memset(io, 0x00, sizeof(ObserverIo_t));
    io->i_alpha = pFOC->iAlpha * pRsSamp->toAmpere;
    io->i_beta = pFOC->iBeta * pRsSamp->toAmpere;
    io->u_alpha = pFOC->pSvpwm->u_alpha;
    io->u_beta = pFOC->pSvpwm->u_beta;
    io->u_dc = pFOC->pSvpwm->pPWM->udc;
    io->id = pFOC->id;
    io->iq = pFOC->iq;
    io->target_speed = pFOC->tar[PID_TYPE_SPEED];
    io->eangle = pFOC->EAngle;
    io->polePairs = pFOC->polePairs;
}

#endif
