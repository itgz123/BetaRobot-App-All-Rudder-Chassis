#ifndef __APP_CHASSIS_H
#define __APP_CHASSIS_H

#include <stdint.h>

void AppChassisInit(void);
void AppChassisRun(float dt, uint64_t time_stamp);

/**
 * @brief 4 个称重传感器实测静态支持力（N，顺序 LF/LB/RB/RF）
 * @param valid 1 = 本组值有效；0 = 本拍不用，动态支持力输出 0
 * @note 称重驱动可每拍/每采样调用；lib_chassis_eskf 只做
 *       Fn_dynamic = Fn_static × ESKF conf。
 */
void AppChassisObserverSetFnStatic(float fn_lf, float fn_lb, float fn_rb, float fn_rf, uint8_t valid);

#endif // !__APP_CHASSIS_H
