#ifndef APP_WHEEL_ID_H
#define APP_WHEEL_ID_H

#include <stdbool.h>
#include <stdint.h>

/* 顺序 LF LB RB RF，方向已统一。速度与力矩用轮端单位，电流和单圈角用电机侧单位。 */
typedef struct
{
    float speed[4], current[4], position[4], temperature[4];
    uint64_t feedback_us[4];
    bool error[4], stop, enabled, imu_valid;
} WheelSample;

void WheelIdInit(void);
bool WheelIdStep(const WheelSample *s, uint64_t now_us, float torque[4]);
void WheelIdSend(const WheelSample *s, uint64_t command_us, const float torque[4]);

#endif
