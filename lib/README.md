# RLS 简单封装（功率/舵向）与底盘专用 SOCP 模型

> 位置：`lib/`。基于根目录 `BetaRobot/lib/lib_rls` 的通用 RLS。
> 两个模块已接入 500 Hz 控制任务：每 20ms 调用一次 Update；功率 RLS 当前更新并输出预测，舵向 RLS 的 `update_enable` 暂为 0（搁置）。二者**都不写回控制参数、不进入控制链路**。
> RLS 调度、更新/预测开关、静态功率标定阈值和归一化尺度统一在 `app_rls_parameter.h`。
> 原 `lib_rls_chassis`（整车质量/惯量/摩擦 RLS）及 `APP_RLS_CHASSIS_*`、`APP_CHASSIS_FRIC_*` 已删除；`lib_chassis_jz_id` 独立进行逐频等效惯量辨识，见 [调试指南 §9](../docs/tuning_guide.md)。
>
> 同目录的 `lib_chassis_torque_alloc.c/.h` 是四轮底盘专用 SOCP 模型（10 变量、单次联合目标或三级字典序、摩擦圆/轮端力矩/功率约束）；其通用 IPM 内核在仓库 `BetaRobot/lib/lib_ipm`，本文件只保留底盘建模、等式降秩、快路径和阶段调度。说明见 [lib_chassis_torque_alloc.md](lib_chassis_torque_alloc.md)。

| 模块 | RLS 辨识 | 先手填/不参与 RLS | 需要的数据 |
|---|---|---|---|
| `lib_rls_power` | `Kt_w`、`k1`、`k2` | `k3_idle`（启动静止自动标定）、初始物理值、RLS 参数、`update_enable` | 超容功率（只含 4 轮向）、4 轮向电流/速度 |
| `lib_rls_steer` | 4 路舵向各自的 `J`、`B`、`Fc` | `Kt_steer`、`bias`、初始值、alpha 由调用方提供 | 4 个舵电机的电流、速度、角加速度 |

## 模型

```text
功率：
P = Kt_w·Σ_wheel(I·ω) + k1·Σ_wheel|ω| + k2·Σ_wheel I² + k3

舵向：
Kt_steer·I - bias = J·alpha + B·omega + Fc·sign(omega)
```

## 接口

每个模块都有：

```c
LibRls<Type>DefaultConfig(&cfg);   /* 先填默认值 */
LibRls<Type>Init(&cfg);            /* 0 成功；-1 配置/solver 非法 */
LibRls<Type>Update(&in, &out);     /* 每拍调用，输出预测和当前参数 */
LibRls<Type>Reset();               /* 恢复初值 */
```

- 库默认 `update_enable=0`；当前 app 用 `APP_RLS_*_UPDATE_ENABLE` 配置：功率=1，舵向=0。拟合参数只写入 RLS 输出结构，未接控制/前馈。
- 输入 `valid` / `valid_mask` 由调用方做新鲜度、反馈、激励、打滑、饱和、换向等门控；模块不替你判断样本是否可辨识。
- 模块内部不做低通滤波；app 当前用 `acc_filt`、steer 预测 LPF 等已有滤波量输入，功率 RLS 直接用超容负载功率和 4 轮原始电流/速度。
- 超容 `chassis_power_w` 只测 4 个轮向电机（规则只限制这 4 个），功率 RLS 不使用舵向电流/速度。
- 功率 RLS 启动值取 data/4 最终收敛值（Kt≈0.0182、k1≈0.0092、k2≈0.135、k3≈4.238）；归一化参数限幅 ±20%，由 `APP_RLS_POWER_PARAM_MIN/MAX` 控制。
- 上电/静止时自动平均 1 s 超容功率作为 `k3_idle_w`，标定完成前功率 RLS 不拟合；之后 `Kt_w/k1/k2` 更新并按当前模型输出预测功率。
- 所有模块静态分配、无 malloc、默认单任务访问。

## 参考与位置

- 模型/门控建议：[rls_plan_and_data_analysis.md](../docs/rls_plan_and_data_analysis.md)
- 参数来源表：[parameter_source_table.md](../docs/parameter_source_table.md)
- 功率参考：`qc_open/wheel_power_ctrl`、half_rudder `app_chassis_power`
- 舵向参考：half_rudder `rls辨识/摩擦辨识` 文档
- 通用 RLS：`BetaRobot/lib/lib_rls`

## 当前 app 接入状态

- `ChassisRlsInit()` 在 `AppChassisInit()` 末尾初始化功率/舵向 2 个 RLS，`update_enable` 取 `app_rls_parameter.h`（功率=1、舵向=0），初始值取现有功率/舵向参数；
- `ChassisRlsUpdate()` 在控制任务中每 20ms 运行一次，功率 RLS 只在超容反馈时间戳更新时拟合并输出预测；舵向 RLS 用当前反馈；
- 控制帧/观测器帧不受 RLS 参数影响；
- RLS 数据通过 67ch RLS VOFA 帧输出（`APP_CHASSIS_VOFA_FRAME_SELECT=RLS`）：
  - CH1~4 功率 Kt_w/k1/k2/k3（k3 为手动静态项）；
  - CH5~10 整车 Jz/尺度离线诊断：w_cmd、w_fb、w_imu、w_fwd、Mz_actual、Mz_cmd；
  - CH14~25 舵向 LF/LB/RB/RF 的 J/B/Fc；
  - CH26 功率更新计数；CH30~33 舵向更新计数；
  - CH34 power valid；CH36 steer valid_mask；CH37 power frozen；CH39 steer frozen mask；
  - CH40~43 功率静态标定诊断；CH44~48 功率预测；
  - CH65~67 CPU。
- 普通固件记录 Jz 诊断时切到 RLS，记录控制量时切 CONTROL。`APP_CHASSIS_JZ_ID_ENABLE=1` 自动改发专用辨识帧。
