/**
 * @file appdrvlib_chassis_qp_alloc.h
 * @brief 全舵底盘 control.md §3：广义力 W=(Fx,Fy,Mz) → 4 轮轮缘力矩/侧向力分配
 *
 * @note 本模块只做力分配，不含任何闭环 PID：
 *   - 最小范数分解（lib_chassis 的 (J⁺)ᵀ·W）；
 *   - QP 分解（摩擦圆内接多边形 + 驱动行力上限，无功率上限）；
 *   - 两路并行计算、按宏选择送电机结果（当前阶段只允许 MIN_NORM）。
 * 闭环控制（云台指令、yaw 双环、前馈、vx/vy 速度误差矢量 PID、w PID、法向力）
 * 在 appdrvlib_chassis_force_ctrl。
 *
 * 分配器输入：当前舵角 + 4 轮法向支持力 + 广义力 W；
 * 输出：最小范数/QP 两路结果 + 送给电机的 selected。
 *
 * 宏（app_parameter.h）：
 *   CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM  是否计算最小范数分解
 *   CHASSIS_ALLOCATOR_COMPUTE_QP        是否计算 QP 分解（需要 DAQP 子模块 + LIB_MALLOC_USED）
 *   CHASSIS_ALLOCATOR_OUTPUT_SELECT     给电机的结果：MIN_NORM / QP
 * 当前阶段：
 *   - 计算两路、给电机 MIN_NORM；
 *   - CHASSIS_ALLOCATOR_OUTPUT_SELECT == QP 分支直接 #error（回退策略还没定）；
 *   - QP 结果只通过 AllocatorData 给 VOFA 判断有效性，不接入控制。
 *
 * @note QP 无解时本层仍给出 s·x0（沿最小范数方向的最大统一缩放，s=wrench_scale），
 *       并置 qp_feasible=0；它只用于诊断/后续回退讨论，当前不会送给电机。
 */

#ifndef __APP_DRVLIB_CHASSIS_QP_ALLOC_H
#define __APP_DRVLIB_CHASSIS_QP_ALLOC_H

#include <stdint.h>
#include "lib_chassis.h"
#include "lib_math_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM 4u
/* 摩擦圆内接正多边形边数（8 = 八边形，半相位：顶点对准驱动/侧向轴） */
#define APP_DRVLIB_CHASSIS_QP_ALLOC_FRICTION_SIDES 8u

/*============================================
 *              低层：QP 力分配
 *============================================*/
/**
 * @brief QP 配置
 * @note mu：轮地摩擦系数；wheel_force_max_n：单轮驱动行力上限（电机力矩/电流折算）
 */
typedef struct
{
    float mu;
    float wheel_force_max_n;
} AppDrvLibChassisQpAllocConfig_s;

/**
 * @brief QP 输出
 * @note torque.wheel_torque[i] = d_i * R_i [N·m]；torque.lateral_force[i] = l_i [N]
 * @note wrench_scale：QP 正常 = 1；无解回退 = 请求 W 的统一缩放比例（0..1）
 * @note qp_feasible：1 = QP 求得可行解；0 = QP 无解，torque 是 s·x0（诊断用）
 * @note exit_flag：DAQP 退出码（负值 = 无解/其它失败；-100 = 更新/求解未成功）；
 *                 只在 qp_feasible=0 或排查 QP 时用
 */
typedef struct
{
    LibChassisTorque_s torque;
    float wrench_scale;
    uint8_t qp_feasible;
    int8_t exit_flag;
} AppDrvLibChassisQpAllocOutput_s;

/**
 * @brief 初始化低层 QP 分配器（一次性）
 * @param inst 已初始化的 lib_chassis 实例（复用其几何配置与行构造）
 * @param cfg  摩擦系数 / 单轮力上限
 * @retval 0 成功；-1 参数非法或 DAQP 初始化失败
 */
int8_t AppDrvLibChassisQpAllocInit(LibChassisInstance_s *inst,
                                   const AppDrvLibChassisQpAllocConfig_s *cfg);

/**
 * @brief 求解一次 QP 力分配
 * @param state        当前舵角（与 lib_chassis 力分配同口径，可用预测舵角）
 * @param normal_force 4 轮法向支持力 [N]（LF/LB/RB/RF），<=0 的法向力按 0 处理
 * @param wrench       期望广义力 W=(Fx [N], Fy [N], Mz [N·m])
 * @param out          分配结果（含是否 QP 有解、无解时的缩放比例）
 * @retval 0 成功（含无解回退，具体看 out->qp_feasible）
 * @retval -1 参数非法 / 未初始化 / J 奇异 / DAQP 更新失败
 */
int8_t AppDrvLibChassisQpAllocSolve(const LibChassisState_s *state,
                                    const float normal_force[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM],
                                    vector3_t wrench,
                                    AppDrvLibChassisQpAllocOutput_s *out);

#ifndef APP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST
/*============================================
 *        上层：广义力 → 4 轮轮缘力矩（最小范数/QP 选择）
 *============================================*/
/**
 * @brief 分配器输出（每拍 Solve 后读取）
 * @note min_norm/qp/selected 的 wheel_torque 单位 N·m，lateral_force 单位 N
 */
typedef struct
{
    float steer_angle[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM]; /* 本拍分配输入舵角（用于 VOFA） */

    /* ---- 最小范数分解 ---- */
    LibChassisTorque_s min_norm;
    uint8_t min_norm_valid;

    /* ---- QP 分解（当前只给 VOFA/诊断） ---- */
    LibChassisTorque_s qp;
    uint8_t qp_valid;      /* 1 = 本拍算出了 QP 结果（可能 qp_feasible=0） */
    uint8_t qp_feasible;   /* 1 = QP 有可行最优解 */
    float qp_wrench_scale; /* QP 正常=1；无解=s */
    int8_t qp_exit_flag;   /* DAQP 退出码；-100 = 更新/求解未成功 */
    uint8_t qp_ready;      /* 1 = QP 分配器初始化成功（不是每拍有效位） */

    /* ---- 送电机的结果 ---- */
    LibChassisTorque_s selected;
    uint8_t alloc_ok;     /* 1 = selected 有效 */
    uint8_t output_is_qp; /* 0 = 当前给电机的是 min_norm（QP 输出分支当前 #error） */
} AppDrvLibChassisAllocatorData_s;

/**
 * @brief 分配器实例（几何实例 + QP 初始化状态 + 本拍输出）
 * @note QP 的低层 workspace 是单实例静态区，所以全项目同时只初始化一个本实例
 */
typedef struct
{
    LibChassisInstance_s chassis; /* 最小范数 / QP 共用的几何实例 */
    uint8_t qp_ready;             /* 1 = QP 分配器初始化成功 */
    AppDrvLibChassisAllocatorData_s data;
} AppDrvLibChassisAllocatorInstance_s;

/**
 * @brief 初始化分配器（最小范数实例 + QP 分配器）
 * @param inst        分配器实例
 * @param chassis_cfg app 的几何配置；本层复制一份独立实例用于分配
 * @param cfg         摩擦系数 / 单轮力上限
 * @retval 0 成功（QP 初始化失败不阻塞，记在 qp_ready）；-1 参数非法；-2 几何实例初始化失败
 */
int8_t AppDrvLibChassisAllocatorInit(AppDrvLibChassisAllocatorInstance_s *inst,
                                     const LibChassisConfig_s *chassis_cfg,
                                     const AppDrvLibChassisQpAllocConfig_s *cfg);

/**
 * @brief 每拍求解一次广义力分配
 * @param inst         分配器实例
 * @param state        当前舵角
 * @param normal_force 4 轮法向支持力（LF/LB/RB/RF）
 * @param wrench       期望广义力 W=(Fx,Fy,Mz)
 * @note 顺序：最小范数 → QP → 按宏选择 selected（当前 MIN_NORM）。
 */
void AppDrvLibChassisAllocatorSolve(AppDrvLibChassisAllocatorInstance_s *inst,
                                    const LibChassisState_s *state,
                                    const float normal_force[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM],
                                    vector3_t wrench);

/**
 * @brief 清空本拍分配结果（力控 block 时用；保留 qp_ready）
 */
void AppDrvLibChassisAllocatorClear(AppDrvLibChassisAllocatorInstance_s *inst);

/**
 * @brief 读取分配结果
 */
const AppDrvLibChassisAllocatorData_s *AppDrvLibChassisAllocatorGetData(
    const AppDrvLibChassisAllocatorInstance_s *inst);
#endif /* !APP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST */

#ifdef __cplusplus
}
#endif

#endif // !__APP_DRVLIB_CHASSIS_QP_ALLOC_H
