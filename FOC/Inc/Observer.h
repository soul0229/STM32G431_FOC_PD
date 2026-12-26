#ifndef __OBSERVER_H__
#define __OBSERVER_H__
#include <stdint.h>
#include <stdbool.h>

/* Only the motor parameters and injection amplitude need tuning. */
#define FOC_DEFAULT_POLE_PAIRS      6
#define SMO_RS_DEFAULT              1.0f        /* phase resistance, ohm */
#define SMO_LD_DEFAULT              0.001f      /* d-axis inductance, H */
#define HFI_UIN_DEFAULT             1.4f        /* high frequency injection voltage, V */

typedef struct
{
    float       rs;
    float       ld;
    float       gain;
    float       i_alpha;
    float       i_beta;
    float       i_alpha_est;
    float       i_beta_est;
    float       u_alpha;
    float       u_beta;
    float       e_alpha_lpf;
    float       e_beta_lpf;
    uint8_t     closed_loop;
    uint16_t    check_cnt;
} Smo_t;

typedef struct
{
    int8_t      dir;
    float       kp;
    float       ki;
    float       ain;
    float       bin;
    float       i_part;
    float       we;
    float       we_lpf;
    uint16_t    angle;          /* 0~65535 = 0~360 electrical degree */
} Pll_t;

typedef struct
{
    float       uin;
    uint8_t     nsd_flag;
    uint8_t     nsd_out;
    uint16_t    nsd_count;
    float       nsd_sum1;
    float       nsd_sum2;
    float       id_ref;
    float       id;
    float       id_last;
    float       id_base;
    float       iq;
    float       iq_last;
    float       iq_base;
    float       i_alpha;
    float       i_alpha_last;
    float       i_alpha_high;
    float       i_alpha_high_last;
    float       i_alpha_out;
    float       i_beta;
    float       i_beta_last;
    float       i_beta_high;
    float       i_beta_high_last;
    float       i_beta_out;
    int8_t      dir;
} Hfi_t;

typedef struct
{
    uint8_t     use_hfi;
    uint16_t    check_cnt;
} HfiSmo_t;

void Smo_Calc(Smo_t *p);
void Hfi_Calc(Hfi_t *p);
void Pll_Calc(Pll_t *p);

#endif
