#ifndef APP_CHASSIS_WHEEL_ID_PARAMETER_H
#define APP_CHASSIS_WHEEL_ID_PARAMETER_H

#include "app_chassis.h"
#include <stdbool.h>
#include <math.h>

#define WHEEL_FRICTION_BREAK_RADPS 22.0f

/* 每个轮位独立标定。正反向摩擦均填幅值，正常力控用实测轮速。 */
typedef struct
{
    bool calibrated;
    float inertia;                   // kg·m²，折算到轮端
    float friction_coulomb_pos;      // N·m
    float friction_coulomb_neg;      // N·m
    float friction_viscous_low_pos;  // B1，N·m·s/rad
    float friction_viscous_low_neg;
    float friction_viscous_high_pos; // B2，高速段完整斜率，N·m·s/rad
    float friction_viscous_high_neg;
    float friction_speed_deadband;   // rad/s，tanh 过零速度尺度
} WheelIdParameter;

/* 四轮架空复测 dense_recommended.csv，固定各轮原惯量后拟合双向分段摩擦。 */
static const WheelIdParameter wheel_id_parameters[APP_WHEEL_NUM] = {
    [APP_WHEEL_LF] = {
        .calibrated = true,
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
    const WheelIdParameter *p = &wheel_id_parameters[wheel];
    if (!p->calibrated || !(p->friction_speed_deadband > 0.0f))
        return 0.0f;
    const bool forward = omega_radps > 0.0f;
    const float fc = forward ? p->friction_coulomb_pos : p->friction_coulomb_neg;
    const float b1 = forward ? p->friction_viscous_low_pos : p->friction_viscous_low_neg;
    const float b2 = forward ? p->friction_viscous_high_pos : p->friction_viscous_high_neg;
    /* 低速段累积到分段点，高速段只对超出部分计入 B2，保证正反向均连续。 */
    const float low = fminf(fmaxf(omega_radps, -WHEEL_FRICTION_BREAK_RADPS), WHEEL_FRICTION_BREAK_RADPS);
    return fc * tanhf(omega_radps / p->friction_speed_deadband) + b1 * low + b2 * (omega_radps - low);
}

/* 平动和偏航的切向加速度投影到实际轮向。轮速、舵角均已换到车体系。 */
static inline float WheelDriveFeedforwardNm(unsigned wheel, float omega, float theta, float x, float y,
                                           float radius, float ax, float ay, float yaw_alpha)
{
    if (!wheel_id_parameters[wheel].calibrated)
        return 0.0f;
    const float along = (ax - y * yaw_alpha) * cosf(theta) + (ay + x * yaw_alpha) * sinf(theta);
    return WheelFrictionTorqueNm(wheel, omega) + wheel_id_parameters[wheel].inertia * (along / radius);
}

#endif
