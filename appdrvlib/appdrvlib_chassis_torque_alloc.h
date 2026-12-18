/**
 * @file appdrvlib_chassis_torque_alloc.h
 * @brief 全舵底盘：广义力 W=(Fx,Fy,Mz) → 4 轮轮缘力矩/侧向力分配
 *
 * 本模块是 app/lib/lib_chassis_torque_alloc 的 app 适配层，只做：
 *   - 用 lib_chassis 的几何/舵角算最小范数分解（当前送电机的默认路径，控制任务内）；
 *   - 用 app/lib/lib_chassis_torque_alloc（内部调用通用 lib_ipm）算联合目标或三级字典序 SOCP 分配（力控分频拍，结果上 VOFA）；
 *   - 按编译期宏选择 selected（当前仍固定为 MIN_NORM）。
 *
 * 宏（app_parameter.h）：
 *   CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM  是否计算最小范数分解
 *   CHASSIS_ALLOCATOR_COMPUTE_SOCP      是否计算新 SOCP 分配器
 *   CHASSIS_ALLOCATOR_OUTPUT_SELECT     送电机的结果：MIN_NORM / SOCP
 * 当前阶段（单任务 500Hz，力控/指令 5 分频 100Hz，舵向/观测 500Hz）：是否计算 SOCP 由 COMPUTE_SOCP 控制；
 * OUTPUT_SELECT=SOCP 分支直接 #error，等并行测试和回退策略确认后再接入。
 */

#ifndef __APP_DRVLIB_CHASSIS_TORQUE_ALLOC_H
#define __APP_DRVLIB_CHASSIS_TORQUE_ALLOC_H

#include <stdint.h>

#include "lib_chassis.h"
#include "lib_chassis_torque_alloc.h"
#include "lib_math_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_DRVLIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM 4u

/* 适配层配置：摩擦系数、单轮驱动行力上限（N） */
typedef struct
{
    float mu;
    float wheel_force_max_n;
    uint64_t (*now_us)(void);
} AppDrvLibChassisTorqueAllocConfig_s;

/* 每拍输出（供 VOFA / Live Watch） */
typedef struct
{
    float steer_angle[APP_DRVLIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM];

    /* 最小范数分解（当前送电机） */
    LibChassisTorque_s min_norm;
    uint8_t min_norm_valid;

    /* 新 SOCP 分配器是否初始化成功 */
    uint8_t socp_ready;

    /* 送电机的 selected */
    LibChassisTorque_s selected;
    uint8_t alloc_ok;
    uint8_t output_is_socp;
} AppDrvLibChassisTorqueAllocData_s;

typedef struct
{
    LibChassisInstance_s chassis; /* 最小范数/几何 */
    AppDrvLibChassisTorqueAllocData_s data;
} AppDrvLibChassisTorqueAllocInstance_s;

/**
 * @brief 初始化适配层（最小范数实例 + app/lib 的 SOCP 模型）
 * @param inst        适配实例
 * @param chassis_cfg app 的几何配置（本层复制）
 * @param cfg         摩擦系数/单轮驱动行力上限
 * @retval 0 成功（SOCP 关闭时 socp_ready=0；启用时初始化失败不阻塞）；
 * @retval -1 参数非法；-2 几何实例初始化失败
 */
int8_t AppDrvLibChassisTorqueAllocInit(AppDrvLibChassisTorqueAllocInstance_s *inst,
                                       const LibChassisConfig_s *chassis_cfg,
                                       const AppDrvLibChassisTorqueAllocConfig_s *cfg);

/**
 * @brief 每拍求解最小范数（控制任务内调用；不触碰 SOCP 求解器）
 * @param inst 适配实例
 * @param in   本拍分配输入（至少 steer/wrench 有效）
 * @note selected 仍按宏选择 MIN_NORM。
 */
void AppDrvLibChassisTorqueAllocSolveMinNorm(AppDrvLibChassisTorqueAllocInstance_s *inst,
                                             const LibChassisTorqueAllocInput_s *in);

/**
 * @brief 在力控分频拍求解一次 SOCP
 * @param inst 适配实例
 * @param in   本拍输入（舵角、法向力、广义力、功率模型）
 * @param out  输出（由调用方持有；本函数不写 inst->data）
 * @retval 0 得到有效结果；-1 参数非法、分配器未就绪或求解失败
 * @note 单实例静态工作区，不可重入。
 */
int8_t AppDrvLibChassisTorqueAllocSolveSocp(AppDrvLibChassisTorqueAllocInstance_s *inst,
                                            const LibChassisTorqueAllocInput_s *in,
                                            LibChassisTorqueAllocOutput_s *out);

/** 清空本拍结果（力控 block / 舵向测试时用；保留 socp_ready） */
void AppDrvLibChassisTorqueAllocClear(AppDrvLibChassisTorqueAllocInstance_s *inst);

/** 读取本拍结果 */
const AppDrvLibChassisTorqueAllocData_s *AppDrvLibChassisTorqueAllocGetData(
    const AppDrvLibChassisTorqueAllocInstance_s *inst);

#ifdef __cplusplus
}
#endif

#endif /* __APP_DRVLIB_CHASSIS_TORQUE_ALLOC_H */
