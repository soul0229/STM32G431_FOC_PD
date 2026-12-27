#ifndef __IDENTIFY_H__
#define __IDENTIFY_H__
#include <stdint.h>
#include <stdbool.h>

#define IDENTIFY_CUR_MAX_DEFAULT    (0.6f)

typedef enum
{
    IDENTIFY_RESISTANCE = 0,
    IDENTIFY_INDUCTANCE,
    IDENTIFY_ENCODER_ALIGN,
    IDENTIFY_DONE
} IdentifyState_t;

typedef struct
{
    IdentifyState_t state;
    uint8_t     flag;
    uint16_t    wait_tim;
    uint16_t    count;

    float       cur_max;
    float       cur_sum;
    float       cur_avg[2];
    float       voltage_set[2];
    float       ls_sum;
    float       ud;

    float       rs;
    float       ls;
    float       ld;
    float       lq;

    uint16_t    calib_cnt;
    int16_t     calib_delta;
    int8_t      calib_dir;
    uint8_t     end_flag;
} Identify_t;

#endif
