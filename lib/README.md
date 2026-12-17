# 三个 RLS 简单封装

> 位置：`app/all_rudder_chassis/lib/`。基于根目录 `lib/lib_rls` 的通用 RLS。
> 三个模块已接入 500 Hz 控制任务：每 20ms 调用一次 Update 只做参数拟合，通过 VOFA RLS 帧发送拟合参数；**不写回控制参数，不使用预测结果**，也不改动电机输出。

| 模块 | RLS 辨识 | 先手填/不参与 RLS | 需要的数据 |
|---|---|---|---|
| `lib_rls_power` | `Kt_w`、`Kt_s`、`k1`、`k2` | `k3_idle`、初始物理值、RLS 参数、`update_enable` | 超容总功率、4 轮 + 4 舵的电流/速度 |
| `lib_rls_chassis` | `m`（x/y 各一份）、`Jz`、6 个广义摩擦项 | `gravity`、初始值；`CHASSIS_CG_HEIGHT`、`APP_CHASSIS_QP_MU` 仍由 app/QP 侧手填 | 实际 3 个广义力、车体加速度/速度、pitch/roll |
| `lib_rls_steer` | 4 路舵向各自的 `J`、`B`、`Fc` | `Kt_steer`、`bias`、初始值、alpha 由调用方提供 | 4 个舵电机的电流、速度、角加速度 |

## 模型

```text
功率：
P = Kt_w·Σ_wheel(I·ω) + Kt_s·Σ_steer(I·ω) + k1·Σ_all|ω| + k2·Σ_all I² + k3

整车：
Fx = m·(ax + g·sin(pitch)) + Fc_x·sign(vx) + B_x·vx
Fy = m·(ay + g·sin(roll))  + Fc_y·sign(vy) + B_y·vy
Mz = Jz·alpha              + Fc_z·sign(w)  + B_z·w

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

- 库默认 `update_enable=0`；当前 app 初始化时置 1，只做在线参数拟合。拟合参数只写入 RLS 输出结构，未接控制/前馈/预测。
- 输入 `valid` / `valid_mask` 由调用方做新鲜度、反馈、激励、打滑、饱和、换向等门控；模块不替你判断样本是否可辨识。
- 模块内部不做低通滤波；app 当前用 `acc_filt`、steer 预测 LPF 等已有滤波量输入，功率 RLS 直接用超容总功率和原始电流/速度。
- 功率模块要求超容功率和 8 个电机在同一口径，且确认 `chassis_power_w` 是否包含舵向电机。
- 整车模块的 `pitch/roll` 符号按当前 app 的坡度前馈约定：`Fx` 用 `+m·g·sin(pitch)`，`Fy` 用 `+m·g·sin(roll)`。
- 所有模块静态分配、无 malloc、默认单任务访问。

## 参考与位置

- 模型/门控建议：[rls_plan_and_data_analysis.md](../docs/rls_plan_and_data_analysis.md)
- 参数来源表：[parameter_source_table.md](../docs/parameter_source_table.md)
- 功率参考：`qc_open/wheel_power_ctrl`、half_rudder `app_chassis_power`
- 摩擦/舵向参考：`other/轮阻力rls拟合`、half_rudder `rls辨识/摩擦辨识` 文档
- 通用 RLS：`lib/lib_rls`

## 当前 app 接入状态

- `ChassisRlsInit()` 在 `AppChassisInit()` 末尾初始化 3 个 RLS，配置 `update_enable=1`，初始值取现有 Kt/质量/摩擦宏；
- `ChassisRlsUpdate()` 在控制任务中每 20ms 运行一次，功率 RLS 只在超容反馈时间戳更新时拟合，整车/舵向 RLS 用当前反馈；
- 控制帧/观测器帧不受 RLS 参数影响；实际 W 由 4 轮反馈扭矩 + 当前实测舵角合成后喂给 `lib_rls_chassis`；
- RLS 数据通过 67ch RLS VOFA 帧输出（`APP_CHASSIS_VOFA_FRAME_SELECT=RLS`）：
  - CH1~4 功率 Kt_w/Kt_s/k1/k2；
  - CH5~13 整车 mass_x/mass_y/Jz/Fc_x/B_x/Fc_y/B_y/Fc_z/B_z；
  - CH14~25 舵向 LF/LB/RB/RF 的 J/B/Fc；
  - CH26~33 更新计数；CH34~39 valid/frozen 标志；CH65~67 CPU。
- 当前 `APP_CHASSIS_VOFA_FRAME_SELECT` 暂设为 RLS；回控制/观测器帧改回 CONTROL/OBSERVER。
