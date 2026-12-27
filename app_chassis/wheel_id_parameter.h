#ifndef APP_CHASSIS_WHEEL_ID_PARAMETER_H
#define APP_CHASSIS_WHEEL_ID_PARAMETER_H

#include "app_chassis.h"
#include <stdbool.h>
#include <math.h>

/* 每个轮位独立标定。正反向摩擦均填幅值，正常力控用实测轮速，架空激励用参考轮速。 */
typedef struct
{
    bool calibrated;
    float inertia;                 // kg·m²，折算到轮端
    float friction_coulomb_pos;    // N·m
    float friction_coulomb_neg;    // N·m
    float friction_viscous_pos;    // N·m·s/rad
    float friction_viscous_neg;    // N·m·s/rad
    float friction_speed_deadband; // rad/s，tanh 过零速度尺度
} WheelIdParameter;

/* 先关闭前馈采集。填入该轮结果后再设 calibrated = true，允许前馈复测。 */
static const WheelIdParameter wheel_id_parameters[APP_WHEEL_NUM] = {
    [APP_WHEEL_LF] = { // 左前，lf.csv 辨识，lf_ff_ki04.csv 复测
        .calibrated = true,
        .inertia = 0.00415f,
        .friction_coulomb_pos = 0.157f,
        .friction_coulomb_neg = 0.1431f,
        .friction_viscous_pos = 0.01155f,
        .friction_viscous_neg = 0.01102f,
        .friction_speed_deadband = 0.4f,
    },
    [APP_WHEEL_LB] = { // lb.csv
        .calibrated = true,
        .inertia = 0.00424f,
        .friction_coulomb_pos = 0.0820f,
        .friction_coulomb_neg = 0.0760f,
        .friction_viscous_pos = 0.00595f,
        .friction_viscous_neg = 0.00546f,
        .friction_speed_deadband = 0.4f,
    },
    [APP_WHEEL_RB] = { // rb.csv
        .calibrated = true,
        .inertia = 0.00405f,
        .friction_coulomb_pos = 0.1299f,
        .friction_coulomb_neg = 0.1175f,
        .friction_viscous_pos = 0.01198f,
        .friction_viscous_neg = 0.01157f,
        .friction_speed_deadband = 0.4f,
    },
    [APP_WHEEL_RF] = { // rf.csv
        .calibrated = true,
        .inertia = 0.00407f,
        .friction_coulomb_pos = 0.0819f,
        .friction_coulomb_neg = 0.0786f,
        .friction_viscous_pos = 0.01069f,
        .friction_viscous_neg = 0.01018f,
        .friction_speed_deadband = 0.4f,
    },
};

/* 架空辨识得到的传动摩擦补偿，轮端 N·m。制动时仍按实际转向选系数。 */
static inline float WheelFrictionTorqueNm(unsigned wheel, float omega_radps)
{
    const WheelIdParameter *p = &wheel_id_parameters[wheel];
    if (!p->calibrated || !(p->friction_speed_deadband > 0.0f))
        return 0.0f;
    const float fc = omega_radps > 0.0f ? p->friction_coulomb_pos : p->friction_coulomb_neg;
    const float b = omega_radps > 0.0f ? p->friction_viscous_pos : p->friction_viscous_neg;
    return fc * tanhf(omega_radps / p->friction_speed_deadband) + b * omega_radps;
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
