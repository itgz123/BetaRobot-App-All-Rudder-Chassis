/**
 * @file lib_rls_chassis.h
 * @brief 整车 RLS 封装：由 3 个广义力、底盘响应/姿态拟合质量、惯量、广义摩擦
 *
 * 三轴模型（车体系；先由调用方扣除/传入已有的已知项）：
 *   Fx = m·(ax + g·sin(pitch)) + Fc_x·sign(vx) + B_x·vx
 *   Fy = m·(ay + g·sin(roll))  + Fc_y·sign(vy) + B_y·vy
 *   Mz = Jz·alpha              + Fc_z·sign(w)  + B_z·w
 *
 * RLS 拟合参数：
 *   x 轴 [m, Fc_x, B_x]
 *   y 轴 [m, Fc_y, B_y]        （m 在 x/y 各估一次，输出两个值）
 *   yaw  [Jz, Fc_z, B_z]
 *
 * 手动填写/外部保留：
 *   gravity、初始质量/摩擦/惯量、RLS 噪声参数；
 *   CHASSIS_CG_HEIGHT、APP_CHASSIS_QP_MU 仍由 app/QP 侧手填，不在本模块内。
 *
 * 约定：
 *   - W=(Fx,Fy,Mz) 是实际广义力；控制帧的请求/分配 W 不能直接当实测；
 *   - pitch/roll 与当前 app 的坡度前馈同号（Fx 重力项 +m·g·sin(pitch)，
 *     Fy +m·g·sin(roll)）；
 *   - 调用方负责实际 W 计算、滤波、激励/打滑/饱和门控后置 valid；
 *   - 本模块只做 RLS 求解与预测，不改控制量、不分配内存、单任务访问。
 *   - 参考：other/轮阻力rls拟合、half_rudder 的 Kt/rls 设计文档与 qc_open/wheel_power_ctrl。
 */

#ifndef __LIB_RLS_CHASSIS_H
#define __LIB_RLS_CHASSIS_H

#include <stdint.h>

#include "lib_rls.h"
#include "app_rls_parameter.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 归一化尺度：RLS 的归一化参数 θ_i 乘以下列尺度得到物理量。 */
#define LIB_RLS_CHASSIS_MASS_SCALE_KG APP_RLS_CHASSIS_MASS_SCALE_KG
#define LIB_RLS_CHASSIS_FC_SCALE_N APP_RLS_CHASSIS_FC_SCALE_N
#define LIB_RLS_CHASSIS_B_SCALE_NS_PER_M APP_RLS_CHASSIS_B_SCALE_NS_PER_M
#define LIB_RLS_CHASSIS_J_SCALE_KGM2 APP_RLS_CHASSIS_J_SCALE_KGM2
#define LIB_RLS_CHASSIS_FC_Z_SCALE_NM APP_RLS_CHASSIS_FC_Z_SCALE_NM
#define LIB_RLS_CHASSIS_B_Z_SCALE_NMS_PER_RAD APP_RLS_CHASSIS_B_Z_SCALE_NMS_PER_RAD

typedef struct
{
    /* 手动初始物理值（RLS 初始 θ = init / scale） */
    float mass_init_kg;
    float fc_x_init_n;
    float b_x_init_ns_per_m;
    float fc_y_init_n;
    float b_y_init_ns_per_m;
    float jz_init_kgm2;
    float fc_z_init_nm;
    float b_z_init_nms_per_rad;
    float gravity_mps2;

    /* lib_rls 配置（RLS 在归一化空间运行） */
    float lambda;
    float p_init;
    float p_min;
    float p_max;
    float param_min;
    float param_max;
    float innovation_limit;

    uint8_t update_enable;
} LibRlsChassisConfig_s;

typedef struct
{
    float fx_n;
    float fy_n;
    float mz_nm;
    float ax_mps2;
    float ay_mps2;
    float alpha_radps2;
    float vx_mps;
    float vy_mps;
    float w_radps;
    float pitch_rad;
    float roll_rad;
    uint8_t valid; /* 调用方完成实际力计算、姿态有效、激励/打滑等门控后置 1 */
} LibRlsChassisInput_s;

typedef struct
{
    /* 输出：9 个物理参数（m 的 x/y 两份结果） */
    float mass_x_kg;
    float mass_y_kg;
    float fc_x_n;
    float b_x_ns_per_m;
    float fc_y_n;
    float b_y_ns_per_m;
    float jz_kgm2;
    float fc_z_nm;
    float b_z_nms_per_rad;

    float predicted_fx_n;
    float predicted_fy_n;
    float predicted_mz_nm;

    float innovation[3]; /* [x, y, yaw]：最近一次被采纳更新的原始新息 */
    LibRls_Status_e status[3];
    uint32_t update_count[3];
    uint8_t frozen[3];
    uint8_t valid;       /* 本拍输入有限且已初始化 */
    uint8_t updated_mask;/* bit0=x, bit1=y, bit2=yaw：本拍成功更新 */
} LibRlsChassisOutput_s;

/** 填默认配置（质量 14kg、摩擦/惯量 0、重力 9.81、update_enable=0）。 */
void LibRlsChassisDefaultConfig(LibRlsChassisConfig_s *cfg);

/** 初始化/重置三轴 RLS；返回 0 成功，-1 配置或 solver 非法。 */
int8_t LibRlsChassisInit(const LibRlsChassisConfig_s *cfg);

/** 恢复三轴初值、清除更新计数（保留配置）。 */
void LibRlsChassisReset(void);

/** 更新一拍：算三轴预测，并在 update_enable && valid && 输入有限时执行 RLS 更新。 */
void LibRlsChassisUpdate(const LibRlsChassisInput_s *in, LibRlsChassisOutput_s *out);

#ifdef __cplusplus
}
#endif

#endif /* __LIB_RLS_CHASSIS_H */
