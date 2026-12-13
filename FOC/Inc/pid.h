#ifndef __PID_H__
#define __PID_H__
#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    PID_TYPE_ID,
    PID_TYPE_IQ,
    PID_TYPE_NUM
} PID_type_t;

typedef struct
{
    float kp;
    float ki;
    float kd;

    float integral_limit;
    float output_limit;

    float target;
    float out;
} pid_t;

typedef struct
{
    bool (*init)(void *this);
    void (*reset)(void *this);
    void (*tar_set)(void *this, PID_type_t type, float target);
    void (*calc)(void *this, PID_type_t type, float feedback);
    pid_t pid[PID_TYPE_NUM];
    void *priv_data;
    void *parent;
} PidCtrl_t;

#endif
