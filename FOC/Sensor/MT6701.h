#ifndef __MT6701_H__
#define __MT6701_H__
#include "FocCommon.h"
#include <stdint.h>

#define MT6701_INIT_AGV_CNT     (4096)
typedef struct
{
    uint8_t     dev_addr;
    uint8_t     mem_addr;
    uint8_t     read_data[2];
    uint16_t    init_avg_cnt;
    uint32_t    ele_offset;
} mt6701_data_t;

extern const Sensor_t sensor_mt6701;

#endif
