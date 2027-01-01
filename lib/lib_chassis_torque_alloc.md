# lib_chassis_torque_alloc — 四轮底盘联合目标 / 三级字典序 SOCP 力分配

按 [`docs/四轮驱动车辆转矩矢量分配的数学建模与求解.md`](../docs/四轮驱动车辆转矩矢量分配的数学建模与求解.md)
实现：上层给出 `W=(Fx,Fy,Mz)`，本 lib 在轮端力矩、轮胎摩擦圆、总功率和
`k_xy/k_z∈[0,1]` 约束下求解。固件使用联合目标确定基准比例，按需固定比例后加权重分配，库默认保留三级字典序模式：

1. 最大化 `k_xy`（纵向/侧向统一降额）；
2. 固定 `k_xy`，最大化 `k_z`（横摆力矩降额）；
3. 固定 `k_xy、k_z`，最小化 `Σ(F_ri² + F_ti²)`。

决策变量 10 个：`[F_r0..F_r3, F_t0..F_t3, k_xy, k_z]`。`F_ri` 沿当前轮面方向
`θ_i`，`F_ti` 沿其逆时针 90°；接地轮矩为 R_i·F_ri，折算到轮端的驱动总力矩为 R_i·F_ri + s·keep_i·feedforward_nm[i]，输出侧向力为 `F_ti`。

## 固件基准解与固定比例重分配

各轮的 friction_reduction 取值为 [0,1]，默认 0。下文涉及摩擦圆的 μN 均按 μN·(1−friction_reduction) 计算，归一化尺度保留原始轮载。固件在调用前将衰减助滑分量后的轮端前馈写入 feedforward_nm，两阶段共享该偏置，feedforward_reduction 置零。

`APP_CHASSIS_SOCP_JOINT_YAW_WEIGHT` 传给 `cfg.joint_yaw_weight`，设为 0 恢复三级模式，正值启用联合模式。当前取 `w=0.5`。最小范数快路径可行时直接给足指令；否则不锁定任何 `k`，只求解一次：

```
min  D(k_xy) + w·D(k_z) + 0.05·Σ[(F_ri/F0)² + (F_ti/F0)²]
D(k) = 0.5·(1-k)² + 0.5·(1-k)
```

`F0` 是每拍的力归一化尺度 `f0_n`。线性项让 `k` 接近 1 时仍有继续跟踪的收益，二次项加重严重降额的代价。相同降额下平移权重是横摆的两倍，不再保证平移优先。保留所有物理约束，不使用单个 `k` 到顶即成功的早停。联合解的 `k_xy_raw/k_z_raw` 等于最终值。

若满指令最小范数解 `F*` 满足等式但违反不等式，沿 `F=αF*`、`k_xy=k_z=α` 求最大允许比例。先取 1、各轮沿候选方向剩余的转矩比和摩擦圆半径比的最小值，再检查 `Aα²+Bα ≤ P_rhs`，其中 `A=Σp_i·F_ri*²`、`B=Σq_i·F_ri*`。若超限，取正根（含纯线性情形），最后乘 `0.9999` 留余量。该点既作初值也作失败备用解，不限制联合求解器重新分配轮力。若无法构造该方向，退回零初值。静态功耗本身超过上限时，现有保守策略只能禁止新增耗功径向力，不能保证总功率达标。

联合模式失败时 `converged=0`，`fallback=4` 表示使用解析缩放点，`3` 表示无可用缩放方向而返回零力。基准 IPM 使用 iterations[0] 和 budget_stop_stage=1。

基准收敛且存在非中性权重或前馈扣减时，LtaRedistribute 将两个 k 移到等式右端，在原约束下最小化 Σw_i(Fr_i²+Ft_i²)。先对 A W^(-1/2) 做 QR，再还原轮力。解析解越界时复用降秩的等式并还原列尺度，从基准力开始做约束 IPM，最多 12 步，使用同一拍剩余软预算。iterations[2] 和 budget_stop_stage=3 记录本次 IPM。

redistribution 值为 1（加权 QR）、2（加权 IPM）、3（仅调前馈）时，keep_i=1−feedforward_reduction[i]。为 0（未执行）或 4（保留基准）时 keep_i=1。各阶段均以本阶段实际前馈计算转矩和功率。基准快路径标志不反映重分配是否使用 IPM。

## 与旧 QP 的区别

| 项 | 旧 QP（DAQP） | 本 lib |
|---|---|---|
| 硬等式 `Jᵀx=W` | 满足不了就整体回退 | `k_xy/k_z` 作为决策变量，在零接地力满足约束时可降额至零 |
| 约束 | 摩擦八边形、驱动行力上限，无功率 | 精确摩擦圆、轮端力矩、凸功率二次约束 |
| 优先级 | 单目标 min-norm，无显式优先级 | 联合加权，或三级字典序：平移 → 横摆 → 均衡 |
| 无解 | 沿 min-norm 方向统一缩放 | 检查功率、收敛和降额系数 |
| 求解器 | 对外部 QP 求解器有依赖 | 通用原对偶内点法在仓库 `BetaRobot/lib/lib_ipm`，本模块只做底盘建模/阶段调度；静态工作区、无堆 |

## 功率约束

`input` 里是文档的逐轮 `k1..k4 + ω`，另加可选 `k_mech` 线性项：

```
b_i = s·keep_i·feedforward_nm[i]/R_i
F_di = F_ri + b_i
P_i = k1_i + k2_i·ω_i² + k3_i·(R_i·F_di)² + k4_i·ω_i + k_mech_i·F_di
P_avail = power_limit_w - Σ(k1_i + k2_i·ω_i² + k4_i·ω_i)
p_i = k3_i·R_i²
q_i = k_mech_i + 2p_i·b_i
P_rhs = P_avail - Σ(p_i·b_i² + k_mech_i·b_i)
Σ(p_i·F_ri² + q_i·F_ri) ≤ P_rhs
```

前馈只平移轮端力矩盒和功率二次式，整车等式、摩擦圆及目标使用接地力。wheel_torque_nm 是接地轮矩，drive_torque_nm 是待下发总轮矩，二者相差 s·keep_i·feedforward_nm[i]。接地力的解析缩放不会再次缩放前馈。

feedforward_power_fraction 默认 0，保留完整前馈。底盘设置为 0.95。当仅前馈的机械功和铜损之和超过 0.95·P_avail 时，按一元二次式正根统一缩放前馈，结果记录在 feedforward_scale。两档总功率上限不变。详见 [固件模型](../docs/SOCP力分配模型、数据来源与实车验证.md)。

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
- 单精度 stage2 固定 `k_xy` 后，线性目标本身没有曲率。对 Newton 矩阵用 `hess_reg=0.1` 限制病态方向，同时对等式 Schur 补单独用 `schur_reg=1e-7`，避免同样大小的正则扰动等式。仅调整求解步，不向目标函数添加代价；联合模式的固定比例重分配也采用这一 Schur 正则，保留默认 Hessian 正则。
- `iterations[0..2]` 分别累计本拍各阶段已完成的 Newton 步，含失败重试，单阶段按 `UINT16_MAX` 饱和。
- `solve_budget_us` 和 `retry_stage_max_iter` 在库中默认均为 0（不限时、各次尝试均沿用 `max_iter`）。启用时间预算时必须提供单调微秒时钟 `now_us`。固件使用 1000 µs 求解软预算，`APP_CHASSIS_SOCP_MAX_ITER=16u` 覆盖库默认的 40 步；联合模式或三级模式 stage1 最多 16 步，联合模式重分配最多 12 步、无重试。三级模式 stage2/3 每次最多 12 步，各最多重试 2 次。
- 提供 `now_us` 时，`ipm_us` 累加本次分配各次 `LibIpmSolve` 的起止时间差（含中断）；两阶段均未执行 IPM 或未配置时钟时为 0。
- 时间预算从模型准备前开始，含抢占。每个新 Newton 步前检查，已收敛的解仍可接受；不能中断正在执行的步或抢占，因此不是硬时限。重分配预算中止时保留已收敛基准，记录 budget_stop_stage=3。基准求解预算中止时不再重试，按模式回退，`converged=0`，`budget_stop_stage` 为 1/2/3；未因预算中止为 0。
- 几何/三角预计算：Init 时算好每轮 `torque_max/radius` 和 `r_ref`；每次 Solve
  开头只算一次 `sin/cos`。等式 A 和秩基按 stage 预计算一次，stage2/3 重试只更新
  右端 b，不重复降秩；`LtaSetEqualityRhs()` 再做丢弃行的 b 一致性检查。
- 最小范数快路径：先用 `k_xy=k_z=1` 代入三条整车等式，按同一套等式秩基直接解
  8 个力的最小范数（不跑 IPM），再检查轮端力矩、摩擦圆、功率、零力掩码和 k 边界；
  可行就获得基准解，`out.min_norm_fast_path=1`，基准迭代数为 0。重分配仍可能运行 IPM。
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

> **耗时警告**：求解器同步阻塞、单实例、不可重入。固件在力控有效时每个 500Hz Chassis 拍调用一次，启用结构化 IPM、冗余力矩约束裁剪及稀疏残差。正常模式下通过检查后同拍下发驱动总轮矩。16 步和 1 ms 软预算均不保证满足 2 ms 任务周期。先在台架核对 TASK 帧 CH54（预算中止）、CH60（整拍超时累计）和 CH64（整拍峰值）。

## 主机自检

```bash
cd lib/tools
./test_chassis_torque_alloc.sh
```

覆盖名义工况、摩擦/功率限制、轮端力矩上限、零法向力、单/双轮可用、零功率、
纯横摆、两种目标的平移/横摆取舍、预算中止、解析缩放回退、功率模型无效、两种模式各 1000 组随机工况；`lib_chassis`
只作为“无约束最小范数”对照，本 lib 自身不依赖 `lib_chassis`。名义工况会检查
`min_norm_fast_path=1`；浮点+`tol=1e-4` 下极端随机工况允许少量回退（自检阈值
≤10%，输出仍 `valid` 且约束检查通过），回退/未收敛数会打印出来。

## 结构化 IPM（可选）

`LibChassisTorqueAllocDefaultConfig` 默认关闭 `use_structured_ipm`。在初始化前将该字段置 1，且
`joint_yaw_weight > 0` 时才启用结构化求解。三级字典序、最小范数快路径、缩放回退及任务调度不变。

对每个轮子的径向和侧向变量，Newton 矩阵的局部块是 `B = diag(dr,dt) + w g gᵀ`，其中 `g` 为该轮摩擦圆梯度。
按 `dr*dt + w*(dt*gr² + dr*gt²)` 计算行列式，避免用大数相减。四个局部块与两个降额标量分别求解，
再对唯一的功率梯度外积做 Sherman–Morrison 秩一修正。等式矩阵仍按实际秩求 Schur 补，支持卸载轮的固定等式。
摩擦圆和功率梯度方向的右端项单独消元，并用同一组消元系数恢复乘子步长，避免贴边时将单精度点积误差放大 `λ/s` 倍。
块求解拒绝的结构或无效分母会触发该步的稠密求解，不重启整轮 IPM。

## 冗余力矩约束裁剪（可选）

`prune_redundant_torque_bounds` 默认关闭，独立于结构化求解开关。开启后逐拍逐轮判断：
若 `μN_i + |b_i| ≤ torque_max_nm[i] / radius_m[i]`，则摩擦圆已保证 `|Fr_i| ≤ μN_i`，
不再添加该轮正负两条力矩约束。电机限制更严时保留两条，固定轮的处理、快路径判据和回退不变。
四轮均着地、功率约束有效且全部可裁剪时，不等式由 17 条降为 9 条。
可行域不变，但内点法的迭代路径和有限精度下的解会改变。

## 稀疏残差求值（可选）

`use_sparse_residuals` 默认关闭，仅在联合目标启用 `use_structured_ipm` 时生效，可独立于力矩裁剪使用。
每次求解首次求值初始化雅可比的结构零和常量，后续在计算不等式时按非零列累加对偶残差。
常见 9 条不等式中，只需累加 16 项而非 90 项。初值、步长、停止准则和稠密回退不变。
推导见 [利用四轮底盘结构简化实时求解](../docs/四轮驱动车辆转矩矢量分配的数学建模与求解.md#利用四轮底盘结构简化实时求解)。

## PC 联合求解对比（四种 IPM 配置、主动集、ADMM）

在应用根目录运行 `taskset -c 4 python3 lib/tools/bench_chassis_solvers.py`，
可换成可用的 CPU 编号或去掉绑核。脚本用 `CC`（默认 GCC）以 `-O3`、单精度编译临时程序，
只在主机测试文件内包含分配器实现，以复用实际的归一化、最小范数初值和 IPM 回调，不参与固件构建。
命令末尾加 `--ipm-only` 可只对比 `1e-4` 下的稠密、结构化、结构化加裁剪、裁剪后再加稀疏残差四种配置，均限制为 16 步；另将 0、1 号轮的
径向力限值分别降至 12 N、24 N，重放激烈组合成输入，检查部分轮子必须保留力矩约束的情况。

框架 `main` 默认只比较四种 IPM 配置。主动集与 ADMM 保存在框架 `feature/socp-solvers`，
可从该分支导出实验库到临时目录，保留当前 `main` 的 IPM 和固件版本锁：

```bash
experimental=$(mktemp -d)
git -C BetaRobot archive feature/socp-solvers lib/lib_socp.h lib/lib_active_set lib/lib_addm | tar -x -C "$experimental"
python3 lib/tools/bench_chassis_solvers.py --experimental-libs "$experimental/lib"
```

固定种子分别生成 10000 组常规（合力 0–100 N、横摆 ±15 N·m）和激烈（0–502 N、±109 N·m）
输入。轮速独立取 ±100 rad/s，随机舵角，按 14 kg 总质量分配支持力，激烈组允许轮子卸载。
功率上限 70 W，使用 RLS 初值；这是合成压力测试，不代表实车工况分布。`mask` 是最小范数解
违反的约束位之和：1 轮端力矩、2 摩擦圆、4 功率。

跳过最小范数快路径命中帧，不计共同建模、输出和回退；计入 IPM 初值装载、主动集和 ADMM 各自的锥转换及求解器初始化。
各 IPM 配置和 ADMM 使用同一解析缩放初值，主动集从目标函数中心开始，均不跨帧热启动。
每组预热 200 帧，每帧轮换顺序测 7 次，按每帧耗时中位数统计，`raw_max` 保留所有单次测量的峰值。
IPM 最多 16 个 Newton 步，主动集最多 64 轮，ADMM 最多 256 轮，均不设墙钟超时。脚本依次以 `1e-4`、`1e-3`、
`1e-2` 运行同一程序，每次重置随机种子，核对工况、帧号与快路径违反掩码。只改变求解器容差，不放宽快路径判据。
`valid` 要求求解器返回成功且原底盘模型归一化等式和不等式最大违反量不超过当前容差；`strict` 始终按 `1e-4` 复核。
`matched` 仅对同一容差下所有参测算法均通过的帧比较耗时和相对稠密 IPM 的解差。`vs IPM 1e-4` 在双方均通过各自容差的帧上
统计两个降额系数差值绝对值的较大者，基准解并非真值。`max excess` 为当前容差通过帧中最大的单轮摩擦力、总功率和单轮力矩超量。
`PrunedIPM vs StructuredIPM` 和 `SparseIPM vs PrunedIPM` 分别对比裁剪、稀疏求值的增量收益。
耗时节省按全部求解帧统计，解差只看双方均通过的帧，`changed_iters` 为迭代次数不同的帧数。
所有解都用未裁剪的完整约束复核，不等式构建与复核均不计时。PC 数据只用于算法对比，板端截止时间需实测整拍。

## 参考

- 数学建模：`docs/四轮驱动车辆转矩矢量分配的数学建模与求解.md`
- SOC 锥几何/欧氏投影：`qc_open/wheel_friction_cone`（`WfcProjectSocpCone`、
  `WfcProjectPlanar2D`）。本 lib 的摩擦圆约束采用同一套二阶锥几何，但完整问题还含
  硬等式、三级目标、轮端力矩盒和功率二次约束，所以求解用原对偶内点法而不是
  逐步投影；qc_open 的投影可作为后续 ADMM/投影法的参考。
