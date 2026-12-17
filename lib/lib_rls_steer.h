/**
 * @file lib_rls_steer.h
 * @brief 舵向/轮组 RLS 封装：由 4 个舵电机电流/速度/角加速度拟合舵向摩擦惯量
 *
 * 每个舵电机独立模型（竖直舵轴；共 4 路）：
 *   Kt·I - bias = J·alpha + B·omega + Fc·sign(omega)
 *
 * RLS 拟合参数：
 *   J    舵向转动惯量（kg·m²）
 *   B    粘滞摩擦系数（N·m/(rad/s)）
 *   Fc   库仑摩擦（N·m）
 *
 * 手动填写（不参与 RLS）：
 *   Kt（舵向转矩常数，先用手册 0.741；后续可由功率 RLS 更新）、bias（常值偏置/
 *   负载补偿）、初始 J/B/Fc、RLS 噪声参数；alpha 由调用方从速度差分/滤波得到。
 *
 * 约定：
 *   - current_a 为电机反馈的实际转矩电流，speed_radps/alpha_radps2 用同一正方向；
 *   - 调用方负责舵向激励、反馈新鲜度、零速/换向/饱和门控，按电机写 valid_mask；
 *   - 本模块不分配内存，4 路 RLS 状态静态，单任务访问。
 *   - 参考：half_rudder 的 rls辨识/摩擦辨识文档；qc_open/wheel_power_ctrl 的数值保护。
 */

#ifndef __LIB_RLS_STEER_H
#define __LIB_RLS_STEER_H

#include <stdint.h>

#include "lib_rls.h"
#include "app_rls_parameter.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LIB_RLS_STEER_MOTOR_NUM 4u

/* 归一化尺度：RLS 的归一化参数 θ_i 乘以下列尺度得到物理量。 */
#define LIB_RLS_STEER_J_SCALE_KGM2 APP_RLS_STEER_J_SCALE_KGM2
#define LIB_RLS_STEER_B_SCALE_NMS_PER_RAD APP_RLS_STEER_B_SCALE_NMS_PER_RAD
#define LIB_RLS_STEER_FC_SCALE_NM APP_RLS_STEER_FC_SCALE_NM

typedef struct
{
    /* 手动值 */
    float kt_nm_per_a;
    float bias_torque_nm;

    /* 手动初始物理值（RLS 初始 θ = init / scale） */
    float j_init_kgm2;
    float b_init_nms_per_rad;
    float fc_init_nm;

    /* lib_rls 配置 */
    float lambda;
    float p_init;
    float p_min;
    float p_max;
    float param_min;
    float param_max;
    float innovation_limit_nm;

    uint8_t update_enable;
} LibRlsSteerConfig_s;

typedef struct
{
    float current_a[LIB_RLS_STEER_MOTOR_NUM];
    float speed_radps[LIB_RLS_STEER_MOTOR_NUM];
    float alpha_radps2[LIB_RLS_STEER_MOTOR_NUM];
    uint8_t valid_mask; /* bit i = 第 i 个舵电机本拍样本有效 */
} LibRlsSteerInput_s;

typedef struct
{
    float j_kgm2[LIB_RLS_STEER_MOTOR_NUM];
    float b_nms_per_rad[LIB_RLS_STEER_MOTOR_NUM];
    float fc_nm[LIB_RLS_STEER_MOTOR_NUM];
    float predicted_torque_nm[LIB_RLS_STEER_MOTOR_NUM];
    float innovation_nm[LIB_RLS_STEER_MOTOR_NUM];

    LibRls_Status_e status[LIB_RLS_STEER_MOTOR_NUM];
    uint32_t update_count[LIB_RLS_STEER_MOTOR_NUM];
    uint8_t frozen[LIB_RLS_STEER_MOTOR_NUM];
    uint8_t updated_mask;
    uint8_t valid_mask; /* 本拍输入有限且对应电机已初始化 */
} LibRlsSteerOutput_s;

/** 填默认配置（Kt=0.741、bias=0、J/B/Fc 初始 0、update_enable=0）。 */
void LibRlsSteerDefaultConfig(LibRlsSteerConfig_s *cfg);

/** 初始化/重置 4 路 RLS；返回 0 成功，-1 配置或 solver 非法。 */
int8_t LibRlsSteerInit(const LibRlsSteerConfig_s *cfg);

/** 恢复 4 路初值、清除更新计数（保留配置）。 */
void LibRlsSteerReset(void);

/** 更新一拍：算 4 路预测，并在 update_enable && 对应 valid bit 时更新 RLS。 */
void LibRlsSteerUpdate(const LibRlsSteerInput_s *in, LibRlsSteerOutput_s *out);

#ifdef __cplusplus
}
#endif

#endif /* __LIB_RLS_STEER_H */
