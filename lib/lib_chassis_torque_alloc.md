# lib_chassis_torque_alloc — 四轮底盘联合目标 / 三级字典序 SOCP 力分配

按 [`docs/四轮驱动车辆转矩矢量分配的数学建模与求解.md`](../docs/四轮驱动车辆转矩矢量分配的数学建模与求解.md)
实现：上层给出 `W=(Fx,Fy,Mz)`，本 lib 在轮端力矩、轮胎摩擦圆、总功率和
`k_xy/k_z∈[0,1]` 约束下求解。固件使用单次联合目标，库默认保留三级字典序模式：

1. 最大化 `k_xy`（纵向/侧向统一降额）；
2. 固定 `k_xy`，最大化 `k_z`（横摆力矩降额）；
3. 固定 `k_xy、k_z`，最小化 `Σ(F_ri² + F_ti²)`。

决策变量 10 个：`[F_r0..F_r3, F_t0..F_t3, k_xy, k_z]`。`F_ri` 沿当前轮面方向
`θ_i`，`F_ti` 沿其逆时针 90°；轮端力矩 `T_i=R_i·F_ri`，输出侧向力为 `F_ti`。

## 固件当前模式：一次联合求解

`APP_CHASSIS_SOCP_JOINT_YAW_WEIGHT` 传给 `cfg.joint_yaw_weight`，设为 0 恢复三级模式，正值启用联合模式。当前取 `w=0.5`。最小范数快路径可行时直接给足指令；否则不锁定任何 `k`，只求解一次：

```
min  D(k_xy) + w·D(k_z) + 0.05·Σ[(F_ri/F0)² + (F_ti/F0)²]
D(k) = 0.5·(1-k)² + 0.5·(1-k)
```

`F0` 是每拍的力归一化尺度 `f0_n`。线性项让 `k` 接近 1 时仍有继续跟踪的收益，二次项加重严重降额的代价。相同降额下平移权重是横摆的两倍，不再保证平移优先。保留所有物理约束，不使用单个 `k` 到顶即成功的早停。联合解的 `k_xy_raw/k_z_raw` 等于最终值。

若满指令最小范数解 `F*` 满足等式但违反不等式，沿 `F=αF*`、`k_xy=k_z=α` 求最大允许比例。先取 1、各轮转矩比和摩擦圆半径比的最小值，再检查 `Aα²+Bα ≤ P_avail`，其中 `A=Σp_i·F_ri*²`、`B=Σq_i·F_ri*`。若超限，取正根（含纯线性情形），最后乘 `0.9999` 留余量。该点既作初值也作失败备用解，不限制联合求解器重新分配轮力。若无法构造该方向，退回零初值。静态功耗本身超过上限时，现有保守策略只能禁止新增耗功径向力，不能保证总功率达标。

联合模式失败时 `converged=0`，`fallback=4` 表示使用解析缩放点，`3` 表示无可用缩放方向而返回零力。只用 `iterations[0]` 和 `budget_stop_stage=1` 统计联合求解，后两阶段和重试计数为零。

## 与旧 QP 的区别

| 项 | 旧 QP（DAQP） | 本 lib |
|---|---|---|
| 硬等式 `Jᵀx=W` | 满足不了就整体回退 | `k_xy/k_z` 作为决策变量，问题恒可行 |
| 约束 | 摩擦八边形、驱动行力上限，无功率 | 精确摩擦圆、轮端力矩、凸功率二次约束 |
| 优先级 | 单目标 min-norm，无显式优先级 | 联合加权，或三级字典序：平移 → 横摆 → 均衡 |
| 无解 | 沿 min-norm 方向统一缩放 | 不需要无解分支；降额系数直接从解里读出 |
| 求解器 | 对外部 QP 求解器有依赖 | 通用原对偶内点法在仓库 `lib/lib_ipm`，本模块只做底盘建模/阶段调度；静态工作区、无堆 |

## 功率约束

`input` 里是文档的逐轮 `k1..k4 + ω`，另加可选 `k_mech` 线性项：

```
P_i = k1_i + k2_i·ω_i² + k3_i·(R_i·F_ri)² + k4_i·ω_i + k_mech_i·F_ri
P_avail = power_limit_w - Σ(k1_i + k2_i·ω_i² + k4_i·ω_i)
```

约束为 `Σ(p_i·F_ri² + q_i·F_ri) ≤ P_avail`，其中 `p_i=k3_i·R_i²`、`q_i=k_mech_i`。
文档原式即 `k_mech=0` 的特例。`k_mech` 用于把轮向功率 RLS 里的机械功率
`R·ω_wheel·F_r` 纳入同一凸约束；app 适配层会用它把现有 4 轮向 RLS 模型映射过来。

退化和无效输入：
- `F_Ni<=0` 或 `μ<=0`：该轮径向、切向力都固定为 0；
- 轮端力矩上限不足：该轮径向力固定为 0，切向力仍可参与摩擦圆；
- `P_avail<=0` 且该轮力会影响功率：保守地把径向力固定为 0；
- 功率系数非有限或 `k3<0`：跳过功率约束，`power_model_valid=0`，其余约束继续求解；
- `W` 非有限、舵角非有限或配置非法：`Solve` 返回负值。

## 数值策略

- 公共接口/输出/底盘模型系数为 `float`；通用 IPM 的标量类型由 `LIB_IPM_USE_DOUBLE` 切换，默认 `float`；默认 `tol=1e-4`。浮点下 H/S
  Cholesky 出现病态时先做对角自适应平移；仍失败则按阶段回退，`fallback`/
  `converged` 会明确标记。
- 单精度 stage2 固定 `k_xy` 后，线性目标本身没有曲率。对 Newton 矩阵用 `hess_reg=0.1` 限制病态方向，同时对等式 Schur 补单独用 `schur_reg=1e-7`，避免同样大小的正则扰动等式。仅调整求解步，不向目标函数添加代价；其余阶段、双精度、收敛阈值和重试上限不变。
- `iterations[0..2]` 分别累计本拍各阶段已完成的 Newton 步，含失败重试，单阶段按 `UINT16_MAX` 饱和。
- `solve_budget_us` 和 `retry_stage_max_iter` 在库中默认均为 0（不限时、各次尝试均沿用 `max_iter`）。启用时间预算时必须提供单调微秒时钟 `now_us`。固件保留 8000 µs 求解软预算，`APP_CHASSIS_SOCP_MAX_ITER=16u` 覆盖库默认的 40 步；联合模式或三级模式 stage1 最多 16 步，stage2/3 每次尝试（含首次）最多 12 步，各最多重试 2 次。
- 提供 `now_us` 时，`ipm_us` 累加本次分配各次 `LibIpmSolve` 的起止时间差（含中断）；快路径或未配置时钟时为 0。
- 时间预算从模型准备前开始，含抢占。每个新 Newton 步前检查，已收敛的解仍可接受；不能中断正在执行的步或抢占，因此不是硬时限。预算中止时不再重试，按模式回退，`converged=0`，`budget_stop_stage` 为 1/2/3；未因预算中止为 0。
- 几何/三角预计算：Init 时算好每轮 `torque_max/radius` 和 `r_ref`；每次 Solve
  开头只算一次 `sin/cos`。等式 A 和秩基按 stage 预计算一次，stage2/3 重试只更新
  右端 b，不重复降秩；`LtaSetEqualityRhs()` 再做丢弃行的 b 一致性检查。
- 最小范数快路径：先用 `k_xy=k_z=1` 代入三条整车等式，按同一套等式秩基直接解
  8 个力的最小范数（不跑 IPM），再检查轮端力矩、摩擦圆、功率、零力掩码和 k 边界；
  可行就立即返回，`out.min_norm_fast_path=1`，`iterations` 为 0。不可行才进入 IPM。
- `min_norm_violation_mask` 记录候选解而非最终输出：0 为快路径，转矩 1、摩擦圆 2、功率 4 按位或；8 表示其他原因无法评估这三类约束。
- stage1/2 的上界是 1：当 `k_xy`（stage1）或 `k_z`（stage2）已到 `1-one_tol` 且
  原问题可行时提前结束该阶段，不等对偶/互补完全收敛；stage3 的 min-norm 不做这个
  提前退出。
- 等式约束不是把 RREF 组合行直接丢给 KKT（会把原等式残差放大），而是用带主元
  的修改 Gram-Schmidt **选出一组线性无关的原始行**，被丢弃行检查右端项一致性。
- stage2 固定 `k_xy` 时留 `min(k_fix_margin, k_fix_rel_margin·k_raw)` 的数值余量，
  防止下一阶段贴着边界不可行；最终 `out->k_xy_raw` 仍给出 stage1 原始最优值。
- 最终 `k_z` 直接使用 stage2 的原始值（不再减余量），因为可用轮不足时减余量反而
  可能破坏可行性。
- 三级模式任一阶段失败会依次回退到上一阶段解/零力，`out->fallback` 标记来源；
  `out->valid=1` 表示有可用输出，`out->converged=1` 表示快路径成功或所选模式完整收敛、无降级。
- 功率 RLS 只是 `input` 的系数来源；本 lib 不依赖 RLS，也不依赖 app/HAL/RTOS。

## 用法

```c
#include "lib_chassis_torque_alloc.h"

LibChassisTorqueAllocConfig_s cfg;
LibChassisTorqueAllocDefaultConfig(&cfg);
cfg.x_m[i] = ...; cfg.y_m[i] = ...; cfg.radius_m[i] = ...;
cfg.torque_max_nm[i] = 6.3f;  /* 轮端力矩上限 */
cfg.mu = 0.7f;
LibChassisTorqueAllocInit(&cfg);

LibChassisTorqueAllocInput_s in = {0};
in.steer_angle_rad[i] = ...;
in.normal_force_n[i] = ...;
in.wrench_fx_n = ...; in.wrench_fy_n = ...; in.wrench_mz_nm = ...;
in.power_enable = 1u; in.power_limit_w = ...;
in.omega_radps[i] = ...;
in.k1_w[i] = ...; in.k2_w_per_radps2[i] = ...;
in.k3_w_per_nm2[i] = ...; in.k4_w_per_radps[i] = ...;
in.k_mech_w_per_n[i] = ...;

LibChassisTorqueAllocOutput_s out;
if (LibChassisTorqueAllocSolve(&in, &out) == 0) {
    /* out.radial_force_n / out.lateral_force_n / out.k_xy / out.k_z ... */
}
```

`LibChassisTorqueAllocDefaultConfig` 填求解器参数并给 `mu` 一个 0.7 的默认值；
几何和 `torque_max_nm` 由调用方填，`mu` 也应在换车/换胎后覆盖。

> **耗时警告**：求解器同步阻塞、单实例、不可重入。`CHASSIS_ALLOCATOR_COMPUTE_SOCP` 启用时，500Hz Chassis 任务按 `force_tick` 五分频，在有效力控拍发送最小范数轮向输出后调用一次。SOCP 只做诊断；16 步和 8 ms 软预算均不保证满足 2 ms 任务周期。先在台架核对 TASK 帧 CH60（整拍超时累计）和 CH64（整拍峰值）。

## 主机自检

```bash
cd app/all_rudder_chassis/lib/tools
./test_chassis_torque_alloc.sh
```

覆盖名义工况、摩擦/功率限制、轮端力矩上限、零法向力、单/双轮可用、零功率、
纯横摆、两种目标的平移/横摆取舍、预算中止、解析缩放回退、功率模型无效、两种模式各 1000 组随机工况；`lib_chassis`
只作为“无约束最小范数”对照，本 lib 自身不依赖 `lib_chassis`。名义工况会检查
`min_norm_fast_path=1`；浮点+`tol=1e-4` 下极端随机工况允许少量回退（自检阈值
≤10%，输出仍 `valid` 且约束检查通过），回退/未收敛数会打印出来。

## 参考

- 数学建模：`app/all_rudder_chassis/docs/四轮驱动车辆转矩矢量分配的数学建模与求解.md`
- SOC 锥几何/欧氏投影：`qc_open/wheel_friction_cone`（`WfcProjectSocpCone`、
  `WfcProjectPlanar2D`）。本 lib 的摩擦圆约束采用同一套二阶锥几何，但完整问题还含
  硬等式、三级目标、轮端力矩盒和功率二次约束，所以求解用原对偶内点法而不是
  逐步投影；qc_open 的投影可作为后续 ADMM/投影法的参考。
