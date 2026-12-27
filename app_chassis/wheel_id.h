#ifndef APP_WHEEL_ID_H
#define APP_WHEEL_ID_H

#include <stdbool.h>
#include <stdint.h>

/* 已按轮向统一符号，仍为电机侧单位。position 是单圈角。 */
typedef struct
{
    float position, speed, current;
    uint64_t feedback_us;
    bool stop, enabled, valid;
} WheelIdSample;

void WheelIdInit(void);
float WheelIdStep(const WheelIdSample *sample, uint64_t now_us); /* 轮端 N·m */
bool WheelIdRunning(void);
void WheelIdSend(const WheelIdSample *sample, uint64_t command_us, float applied_nm);

#endif
