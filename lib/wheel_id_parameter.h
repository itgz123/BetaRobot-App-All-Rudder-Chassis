#ifndef APP_CHASSIS_WHEEL_ID_PARAMETER_H
#define APP_CHASSIS_WHEEL_ID_PARAMETER_H

#include "app_chassis.h"
#include "lib_motor_dynamics.h"
#include <math.h>

/* 外力和超速观测共用 CAN 时间基准与一阶低通时间常数。 */
enum { WHEEL_OBS_MAX_GAP_US = 20000u, WHEEL_OBS_TAU_US = 20000u };
static const LibMotorLoadConfig_s wheel_load_filter = {
    .max_gap_us = WHEEL_OBS_MAX_GAP_US,
    .tau_us = WHEEL_OBS_TAU_US,
};

#define WHEEL_FRICTION_BREAK_RADPS 22.0f

/* 四轮架空复测 dense_recommended.csv，固定各轮原惯量后拟合双向分段摩擦。 */
static const LibMotorDynamicsConfig_s wheel_id_parameters[APP_WHEEL_NUM] = {
    [APP_WHEEL_LF] = {
        .calibrated = true,
        .friction_break_radps = WHEEL_FRICTION_BREAK_RADPS,
        .inertia = 0.00415f,
        .friction_coulomb_pos = 0.144608369f,
        .friction_coulomb_neg = 0.138807127f,
        .friction_viscous_low_pos = 0.00720346744f,
        .friction_viscous_low_neg = 0.00776754867f,
        .friction_viscous_high_pos = 0.00535117387f,
        .friction_viscous_high_neg = 0.0046379585f,
        .friction_speed_deadband = 0.4f,
    },
    [APP_WHEEL_LB] = {
        .calibrated = true,
        .friction_break_radps = WHEEL_FRICTION_BREAK_RADPS,
        .inertia = 0.00424f,
        .friction_coulomb_pos = 0.0857960604f,
        .friction_coulomb_neg = 0.0828895844f,
        .friction_viscous_low_pos = 0.00358660098f,
        .friction_viscous_low_neg = 0.00332454405f,
        .friction_viscous_high_pos = 0.00162895162f,
        .friction_viscous_high_neg = 0.00117898063f,
        .friction_speed_deadband = 0.4f,
    },
    [APP_WHEEL_RB] = {
        .calibrated = true,
        .friction_break_radps = WHEEL_FRICTION_BREAK_RADPS,
        .inertia = 0.00405f,
        .friction_coulomb_pos = 0.113102232f,
        .friction_coulomb_neg = 0.12313727f,
        .friction_viscous_low_pos = 0.00922450418f,
        .friction_viscous_low_neg = 0.00688421579f,
        .friction_viscous_high_pos = 0.00279497994f,
        .friction_viscous_high_neg = 0.00268590621f,
        .friction_speed_deadband = 0.4f,
    },
    [APP_WHEEL_RF] = {
        .calibrated = true,
        .friction_break_radps = WHEEL_FRICTION_BREAK_RADPS,
        .inertia = 0.00407f,
        .friction_coulomb_pos = 0.082470924f,
        .friction_coulomb_neg = 0.0876927937f,
        .friction_viscous_low_pos = 0.0072781775f,
        .friction_viscous_low_neg = 0.00577715653f,
        .friction_viscous_high_pos = 0.00258046211f,
        .friction_viscous_high_neg = 0.00279294626f,
        .friction_speed_deadband = 0.4f,
    },
};

/* 架空辨识得到的传动摩擦补偿，轮端 N·m。制动时仍按实际转向选系数。 */
static inline float WheelFrictionTorqueNm(unsigned wheel, float omega_radps)
{
    return LibMotorDynamicsFrictionNm(&wheel_id_parameters[wheel], omega_radps);
}

/* 平动和偏航的切向加速度投影到实际轮向。轮速、舵角均已换到车体系。 */
static inline float WheelDriveFeedforwardNm(unsigned wheel, float omega, float theta, float x, float y,
                                           float radius, float ax, float ay, float yaw_alpha)
{
    const float along = (ax - y * yaw_alpha) * cosf(theta) + (ay + x * yaw_alpha) * sinf(theta);
    return LibMotorDynamicsFeedforwardNm(&wheel_id_parameters[wheel], omega, along / radius);
}

#endif
