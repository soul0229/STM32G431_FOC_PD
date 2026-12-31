#include "FocCommon.h"
#include "HybridObserver.h"
#include "ObserverLocal.h"
#include <math.h>

typedef struct
{
    const ObserverOpts_t *smo_ops;
    const ObserverOpts_t *hfi_ops;
    void        *smo_priv;
    void        *hfi_priv;
    uint8_t     use_hfi;
    uint16_t    check_cnt;
} HybridObserver_t;

static void hybrid_calc(void *priv, FOC_t *pFOC, ObserverIo_t *io)
{
    HybridObserver_t *p = (HybridObserver_t *)priv;

    ObserverIo_t smo_io = *io;
    ObserverIo_t hfi_io = *io;

    smo_io.free_run = 1;
    p->smo_ops->calc(p->smo_priv, pFOC, &smo_io);
    uint16_t smo_eangle = pFOC->EAngle;
    float smo_speed = pFOC->speed;

    p->hfi_ops->calc(p->hfi_priv, pFOC, &hfi_io);
    uint16_t hfi_eangle = pFOC->EAngle;
    float hfi_speed = pFOC->speed;

    if(p->use_hfi)
    {
        int16_t angle_err = (int16_t)(hfi_eangle - smo_eangle);
        if((fabsf(smo_speed) > HYBRID_HFI_TO_SMO_SPEED)
           && (fabsf((float)angle_err) < (float)HYBRID_ANGLE_ERR_LIMIT))
        {
            p->check_cnt++;
        }
        else if(p->check_cnt > 0)
        {
            p->check_cnt--;
        }
        if(p->check_cnt > HYBRID_CHECK_CNT)
        {
            p->use_hfi = 0;
            p->check_cnt = 0;
        }
    }
    else
    {
        if(fabsf(smo_speed) < HYBRID_SMO_TO_HFI_SPEED)
        {
            p->use_hfi = 1;
            p->check_cnt = 0;
        }
    }

    if(p->use_hfi)
    {
        pFOC->EAngle = hfi_eangle;
        pFOC->speed = hfi_speed;
        *io = hfi_io;
    }
    else
    {
        pFOC->EAngle = smo_eangle;
        pFOC->speed = smo_speed;
        *io = smo_io;
        io->ud_inject = 0.0f;
        io->id_ref = 0.0f;
        io->id_fb = pFOC->id;
        io->iq_fb = pFOC->iq;
    }
    io->closed_loop = 1;
    io->iq_ref = 0.0f;
}

static void hybrid_deinit(void *priv)
{
    HybridObserver_t *p = (HybridObserver_t *)priv;
    if(p->smo_ops->deinit)
    {
        p->smo_ops->deinit(p->smo_priv);
    }
    if(p->hfi_ops->deinit)
    {
        p->hfi_ops->deinit(p->hfi_priv);
    }
    free(p);
}

static void *hybrid_create(void)
{
    HybridObserver_t *p = (HybridObserver_t *)malloc(sizeof(HybridObserver_t));
    if(p == NULL)
    {
        return NULL;
    }
    memset(p, 0x00, sizeof(HybridObserver_t));
    p->smo_ops = Observer_find(OBSERVER_TYPE_SMO);
    p->hfi_ops = Observer_find(OBSERVER_TYPE_HFI);
    if((p->smo_ops == NULL) || (p->hfi_ops == NULL))
    {
        free(p);
        return NULL;
    }
    p->smo_priv = p->smo_ops->create();
    p->hfi_priv = p->hfi_ops->create();
    p->use_hfi = 1;
    return p;
}

OBSERVER_FUNC(hybrid_observer) =
{
    .type   = OBSERVER_TYPE_HFI_SMO,
    .create = hybrid_create,
    .calc   = hybrid_calc,
    .deinit = hybrid_deinit,
};
