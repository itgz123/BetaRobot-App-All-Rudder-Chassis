/**
 * @file lib_rls_power.h
 * @brief 功率 RLS 封装：由超容功率 + 8 个电机电流/速度拟合功率模型
 *
 * 模型（电机侧，8 电机求和；4 轮 + 4 舵）：
 *   P_meas = Kt_w·Σ_wheel(I·ω) + Kt_s·Σ_steer(I·ω)
 *          + k1·Σ_all|ω| + k2·Σ_all I² + k3
 *
 * RLS 拟合参数（物理量）：
 *   Kt_w  轮向电机转矩常数（Nm/A，电机侧）
 *   Kt_s  舵向电机转矩常数（Nm/A，电机侧）
 *   k1    与转速相关的损耗系数（W/(rad/s)）
 *   k2    与电流平方相关的损耗系数（W/A²）
 *
 * 手动填写（不参与 RLS）：
 *   k3_idle_w   静止/静态损耗；与 k1/k2 在低激励时易共线，先静态标定
 *   update_enable、RLS 噪声/协方差参数、初始物理值
 *
 * 归一化：RLS 在归一化参数空间运行，固定尺度见 LIB_RLS_POWER_*_SCALE。
 * 要求调用方保证：current_a 与 speed_radps 使用同一正方向；输入已滤波/门控；
 * 超容功率确实包含这 8 个电机；更新率通常 20~100 ms，不必跟着 500 Hz 控制跑。
 * 本模块不分配内存，状态静态，默认只允许单任务访问。
 * 参考：qc_open/wheel_power_ctrl、half_rudder app_chassis_power。
 */

#ifndef __LIB_RLS_POWER_H
#define __LIB_RLS_POWER_H

#include <stdint.h>

#include "lib_rls.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LIB_RLS_POWER_WHEEL_NUM 4u
#define LIB_RLS_POWER_STEER_NUM 4u
#define LIB_RLS_POWER_MOTOR_NUM 8u

/* 归一化尺度：RLS 的归一化参数 θ_i 乘以下列尺度得到物理量。 */
#define LIB_RLS_POWER_KT_WHEEL_SCALE 0.02f
#define LIB_RLS_POWER_KT_STEER_SCALE 0.741f
#define LIB_RLS_POWER_K1_SCALE 0.01f
#define LIB_RLS_POWER_K2_SCALE 0.01f

typedef struct
{
    /* 手动初始物理值（RLS 初始 θ = init / scale） */
    float kt_wheel_init_nm_per_a;
    float kt_steer_init_nm_per_a;
    float k1_init_w_per_radps;
    float k2_init_w_per_a2;
    float k3_idle_w; /* 手动：静态损耗 */

    /* lib_rls 配置（RLS 在归一化空间运行） */
    float lambda;
    float p_init;
    float p_min;
    float p_max;
    float param_min;
    float param_max;
    float innovation_limit_w;

    uint8_t update_enable; /* 0 = 只预测；1 = 满足 valid 时更新 RLS */
} LibRlsPowerConfig_s;

typedef struct
{
    /* 前 4 个轮向（LF/LB/RB/RF），后 4 个舵向（LF/LB/RB/RF） */
    float power_meas_w;
    float current_a[LIB_RLS_POWER_MOTOR_NUM];
    float speed_radps[LIB_RLS_POWER_MOTOR_NUM];
    uint8_t valid; /* 由调用方完成新鲜度/激励/低通门控后置 1 */
} LibRlsPowerInput_s;

typedef struct
{
    float kt_wheel_nm_per_a;
    float kt_steer_nm_per_a;
    float k1_w_per_radps;
    float k2_w_per_a2;
    float k3_idle_w;

    float mechanical_wheel_w;
    float mechanical_steer_w;
    float speed_loss_w;
    float copper_loss_w;
    float predicted_power_w;
    float innovation_w;

    LibRls_Status_e status;
    uint32_t update_count;
    uint8_t frozen;
    uint8_t valid;   /* 本拍输入有限且已初始化 */
    uint8_t updated; /* 本拍实际执行了一次成功更新 */
} LibRlsPowerOutput_s;

/** 填默认配置（初始 Kt 用手册值，k3=0，update_enable=0）。 */
void LibRlsPowerDefaultConfig(LibRlsPowerConfig_s *cfg);

/** 初始化/重置 RLS；返回 0 成功，-1 配置或 solver 非法。 */
int8_t LibRlsPowerInit(const LibRlsPowerConfig_s *cfg);

/** 恢复初值、清除更新计数（保留配置）。 */
void LibRlsPowerReset(void);

/** 更新一拍：算预测，并在 update_enable && valid && 输入有限时执行一次 RLS 更新。 */
void LibRlsPowerUpdate(const LibRlsPowerInput_s *in, LibRlsPowerOutput_s *out);

#ifdef __cplusplus
}
#endif

#endif /* __LIB_RLS_POWER_H */
