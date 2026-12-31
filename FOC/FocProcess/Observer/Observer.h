#ifndef __OBSERVER_H__
#define __OBSERVER_H__
#include <stdint.h>
#include <stdbool.h>

#define FOC_DEFAULT_POLE_PAIRS      6

typedef enum
{
    OBSERVER_TYPE_SMO = 0,
    OBSERVER_TYPE_HFI,
    OBSERVER_TYPE_HFI_SMO,
    OBSERVER_TYPE_MAX
} ObserverType_t;

typedef struct
{
    ObserverType_t type;
} ObserverParam_t;

typedef struct
{
    uint8_t     free_run;       /* internal: run observer directly without open-loop start */

    /* outputs */
    float       id_fb;          /* current loop feedback */
    float       iq_fb;
    float       id_ref;         /* d-axis current target (HFI NSD) */
    float       ud_inject;      /* HFI voltage to add on d-axis */
    float       iq_ref;         /* open-loop Iq target when closed_loop == 0 */
    uint8_t     closed_loop;    /* 0: open-loop drag, 1: observer closed loop */
} ObserverIo_t;

typedef struct
{
    ObserverType_t type;
    void        *(*create)(void);
    void        (*calc)(void *priv, FOC_t *pFOC, ObserverIo_t *io);
    void        (*deinit)(void *priv);
} ObserverOpts_t;

typedef struct
{
    const ObserverOpts_t *opts;
    void        *priv;
    void        *parent;
} Observer_t;

#define OBSERVER_FUNC(name)  __attribute__((used, section(".observer"))) const ObserverOpts_t name##_func

#endif
