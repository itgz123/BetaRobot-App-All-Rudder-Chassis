#ifndef APP_VOFA_CFG_H
#define APP_VOFA_CFG_H

#include "app_parameter.h"

#define VOFA_UART UART_10
#if APP_CHASSIS_WHEEL_ID_ENABLE
#define VOFA_CHANNELS 23
#elif APP_CHASSIS_MU_ID_ENABLE
#define VOFA_CHANNELS 36
#else
#define VOFA_CHANNELS APP_CHASSIS_VOFA_CH_NUM
#endif

#endif
