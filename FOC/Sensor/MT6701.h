#ifndef __MT6701_H__
#define __MT6701_H__
#include "FocCommon.h"

#define MT6701_INIT_AGV_CNT     (4096)
typedef struct
{
    uint16_t    init_avg_cnt;
    uint32_t    ele_offset;
} mt6701_data_t;

#endif
