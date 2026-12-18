# 当前硬件下的 RLS / 辨识数据可用性分析

> 2026-12-17：整车 RLS（`lib_rls_chassis`、`APP_RLS_CHASSIS_*`、`APP_CHASSIS_FRIC_*`）已删除；当前只保留功率/舵向 RLS。本文中整车 RLS 的模型/数据可用性内容作为历史分析保留，不再代表当前代码。

> 依据你给出的计划：调参、辨识、功率 RLS、整车 RLS、轮组 RLS、官方手册。
>
> 当前硬件：4 个轮向 M3508 + 4 个舵向 GM6020（共 8 个电机）、1 个 BMI088 IMU、1 个 YQ2027 超级电容。没有称重/六维力/轮力传感器，也没有额外 IMU 或视觉/里程计。

## 0. 你的计划与当前来源表的映射

| 计划类型 | 当前表来源 | 当前项数 | 说明 |
|---|---|---:|---|
| 调参 | `调参` | 117 | 已单独开 `## 调参` 标题；PID、滤波、ESKF 噪声、限幅、阈值等 |
| 辨识 | `辨识` | 8 | 离线实验 + VOFA + PC 脚本；包括 IMU 零偏/温漂、`CHASSIS_CG_HEIGHT` 等 |
| 功率 RLS | `调参`（`APP_RLS_POWER_*`） | 16 | `lib_rls_power` 已建；宏在 app_rls_parameter.h，当前仍归调参；数据/4 已收敛 |
| 整车 RLS（已删除） | — | 0 | `lib_rls_chassis`、`APP_RLS_CHASSIS_*`、`APP_CHASSIS_FRIC_*` 已删除；整车 Jz 改离线辨识 |
| 舵向 RLS | `舵向rls` | 6 | `lib_rls_steer` 已建；6 个 `APP_STEER_PREDICT_*` 已从 `调参`/`优化算法设置` 移入；J/B/Fc 在模块配置中，尚未写成 robot/app 宏 |
| 官方手册 | `官方手册` | 6 | 轮向 Kt=0.02、舵向 Kt=0.741，以及 M3508 20A/9400/9085rpm、GM6020 320rpm；按你的计划先用手册值 |

当前 `## 参数主表` 为 22 项：`辨识` 8、`rls` 2、`舵向rls` 6、`官方手册` 6；来源列已全部填写。

> 当前 `rls` 只剩 `APP_CHASSIS_YAW_INERTIA` 和 `APP_CHASSIS_ALLOC_MU` 两项；整车 RLS 代码/参数已删除。

## 1. 当前数据在哪里

### 1.1 8 个电机反馈

电机反馈结构 `DrvDJIMotorBroadcastData_s` 已包含：

| 字段 | 含义 | 用途 |
|---|---|---|
| `position` | 单圈位置 | 舵角 |
| `speed` | 转速 (rad/s) | 功率、轮速正解、舵向预测 |
| `torque` | 扭矩，按当前 Kt 换算 | 反馈扭矩/力 |
| `current` | 电调实际转矩电流 (A) | 功率模型、Kt 拟合、实测力矩 |
| `temperature` | 温度 | 热模型/限幅 |
| `timestamp_us` | 帧时间戳 | 对齐 |

- 轮向 4 个 M3508：`g_chassis_wheel_data`，有 `speed/current/torque/temperature`；减速比 268/17，轮半径 0.05025 m。
- 舵向 4 个 GM6020：`g_chassis_steer_data`，有 `position/speed/current/torque/temperature`；直驱。
- 当前控制 VOFA **没有**这些电机的电流/速度；观测器帧有轮速正解/舵角，但没有电流。固件里能读到，需加日志。

### 1.2 IMU 和超级电容

| 数据 | 来源 | 当前记录情况 |
|---|---|---|
| 机体系 gyro / acc | BMI088 / ESKF | 观测器帧 CH58~63 有；控制帧只有 `acc_filt` |
| roll/pitch/yaw、w | ESKF/IMU | 观测器帧 CH1~3、CH11~13 等有 |
| 车体 vx/vy、IMU 角速度 | ESKF | 控制帧 CH7~9、观测器帧有 |
| IMU 温度 | BMI088 驱动 | 目前未上 VOFA |
| 超容负载功率 `chassis_power_w` | `g_super_cap_data` | 固件有，**当前 VOFA 未记录** |
| 超容上游功率 `referee_power_w` | 同上 | 固件有，未记录 |
| `chassis_power_limit_w`、`cap_energy_percent` | 同上 | 固件有，未记录 |
| 4 轮称重静载 `fn_static` | `obs.fn_static` | 无称重驱动；当前 app 用 4 轮标称质量 × g 算出，`fn_static_valid=1`；控制帧 N 仍是模型值 |

> 当前控制帧的 `W=(Fx,Fy,Mz)` 是请求/分配量，不是实测广义力；CH25~40 是分配器输出。做 RLS 时不能把它当作实际力。

### 1.3 当前 VOFA 帧的缺口

- 控制帧（67ch）：有请求/分配 W、车体速度、模型 N、舵角、分配力矩、`acc_filt`、FF、PID、CPU；没有 8 个电机的电流/转速、超容功率、IMU 温度。
- 观测器帧：有 IMU 姿态/gyro/acc、轮速正解、舵角、静/动态支持力；没有电机电流、超容功率。
- 实际广义力需要由“4 轮电机实测扭矩/电流 + 实际舵角 + 轮半径/减速比”计算，当前没有计算/记录。
- 超容 `chassis_power_w` 只测 4 个轮向电机；规则只限制这 4 个轮向电机功率。舵向功率不在该信号里，功率 RLS 只用 4 轮电流/速度。

## 2. 各 RLS / 辨识的可行性

| 任务 | 当前硬件是否够 | 方便程度 | 依赖数据 | 主要限制 |
|---|---|---|---|---|
| 功率 RLS | 够，只缺日志 | **高** | 超容功率（4 轮向）+ 4 轮 speed/current + Kt_w + 损耗模型 | 只针对轮向；Kt_w 与损耗系数同时自由拟合可能共线；需激励 |
| 轮组 RLS | 够，只缺日志 | **高** | 4 舵机角度/速度/电流 | Kt_steer；负载转矩不可直接测；需舵向激励 |
| 整车 RLS | 基本够，需补实际力计算 | **中高** | 4 轮实测扭矩/电流 + 舵角算 3 个广义力；IMU 姿态/角速度/加速度；车体响应；质量/几何 | 没有称重/轮力/滑移传感器；CG 高度、新分配器 μ 不易单独辨识 |
| 离线辨识 | 够（部分项不够） | **中高** | VOFA 数据 + PC 脚本；IMU、轮速、舵机、超容 | `CHASSIS_CG_HEIGHT` 在无称重时不可辨识；温漂需长时温度激励 |
| 官方手册 Kt | 够 | 高 | 手册值 | 只是初值；Kt 误差会影响整车/功率 RLS |

### 2.1 功率 RLS

**最方便，应优先做。** 现有设备已经齐了：超容 `chassis_power_w` 只测 4 个轮向电机，4 轮反馈给 speed/current。

建议模型（只对 4 个轮向电机）：

```text
P_meas ≈ Kt_w·Σ_wheel I_w·ω_w + k1·Σ_wheel|ω| + k2·Σ_wheel I² + k3
```

- 输入：`chassis_power_w`（4 轮向负载功率）；4 个轮向的 `speed/current`；可选 IMU/温度。
- 未知量：Kt_w（或固定手册值）、损耗 k1/k2/k3。
- 拟合顺序建议：
  1. 先固定手册 Kt_w=0.02，拟合 k1/k2/k3 并验证功率预测；
  2. 再做独立激励（直线加减速、不同转速段），逐步放开 Kt_w。
- 便利点：不需要额外传感器，只需把 `g_super_cap_data` 和 4 轮电流/转速加入日志；超容的 `referee_power_w` 可用来对照/分离上游转换损耗。
- 注意：只使用 4 个轮向；舵向电流/速度不能进这个模型（否则会把不存在的舵向功率压进 Kt_w/k2）。电流/速度的符号、方向、电机侧/轮侧必须统一。
- 当前 `APP_WHEEL_TORQUE_CONSTANT` 是手册初始值，后续可由功率 RLS 拟合；但 Kt_w、损耗系数同时自由拟合时可能共线，建议先用固定 Kt_w 跑通。
- 当前 app 在上电/静止时自动平均 1 s 的 `chassis_power_w` 作为 `k3_idle_w`；标定完成前功率 RLS 不更新。功率 RLS 启动值取 data/4 最终收敛值（Kt≈0.0182、k1≈0.0092、k2≈0.135、k3≈4.238），归一化尺度等于最终值，`APP_RLS_POWER_PARAM_MIN/MAX=0.8/1.2` 把参数限在最终值 ±20%。功率 RLS 当前只发 VOFA/预测，不接入控制。

### 2.2 整车 RLS

**基本可行，但比功率/轮组 RLS 多一步“实际广义力”计算。**

当前可用：

- 4 轮电机反馈电流/扭矩/转速 → 每个轮子的实际纵向力（沿舵角方向），再合成为车体 3 个广义力 `(Fx,Fy,Mz)`；
- 4 个舵角（实测）；
- IMU：roll/pitch/yaw、gyro、acc；
- 车体 vx/vy/w（ESKF/轮速正解）；
- 质量已知来自 SW（14kg），几何/轮半径/减速比已确认或已记录。

建议模型：

```text
[Fx_actual, Fy_actual, Mz_actual] ≈ 惯性项(M, Jz) + 摩擦项(dry/viscous) + 重力/坡度项
```

- 可拟合：整车广义摩擦（dry/viscous）、yaw 惯量、有效质量/质心偏移（在 Kt/轮径尺度确定后）。
- 需要激励：加减速、左右转向、原地/低速 yaw 等，使 3 个广义力和响应都有足够激励；保持舵角/速度门控。
- 用于姿态闭环前馈：把辨识出的质量/惯量/摩擦/坡度项填入当前前馈模块；IMU 姿态负责坡度/姿态，电机反馈负责实际 W。
- **限制**：
  - 当前没有称重/轮力/滑移传感器；`CHASSIS_CG_HEIGHT`（质心高度）主要影响载荷转移，IMU+电机反馈无法直接观测各轮法向力，不能可靠辨识；建议机械实测/称重或后续加称重。
  - `APP_CHASSIS_ALLOC_MU` 是摩擦圆 μ，不是广义摩擦系数；没有滑移/轮力/称重，单独辨识困难，建议先保留手动或做专门滑移试验。
  - `W_actual` 目前未计算/记录，需要先加算法和日志；只用控制帧的请求 W 会把控制器输出当成实际力，辨识会有偏。
  - 轮向 Kt / 轮半径 / 陀螺尺度未最终统一，会直接影响 W 和速度/角速度。

### 2.3 轮组 RLS（舵向）

**也很方便，硬件只需要舵电机反馈。**

- 4 个 GM6020 已有 `position/speed/current/torque/temperature`；当前控制帧有舵角，但电流/速度需要新增日志。
- 拟合模型：

```text
J_s·alpha + B_s·omega + Fc_s·sign(omega) + T_load ≈ Kt_s·I_s
```

- 可辨识：舵向 J/B/Fc（摩擦/惯量），配合 `Kt_s` 手册值；T_load 是轮胎/地面反力，测试工况要固定/门控。现已落成 `lib_rls_steer`：4 路电机各一个 3 参数 RLS，Kt/bias 手动。
- 用途：预测舵角（`APP_STEER_PREDICT_*` 6 项已改标 `舵向rls`；J/B/Fc RLS 输出可作为预测/前馈模型，DELAY/GAIN 仍先手填）、改善舵向预测和前馈。
- 工作：
  - 需要舵向激励（电压/电流/位置阶跃或正弦），测电流、速度、角度；最好正反双向、多个速度段。
  - 当前舵向是电压控制（GM6020_V），电流反馈是实际转矩电流；Kt 手册 0.741，后续可与功率 RLS 的 Kt 拟合结合。
  - `APP_STEER_PREDICT_DELAY_S` 更偏系统时延辨识（离线可做），与 J/B/Fc 的动力学 RLS 不是同一个参数；`ACCEL_GAIN` 可与模型辨识一起校。
- 当前没有额外的舵向扭矩/力传感器，T_load 只能作为集总扰动/特定工况下标定；测试时注意轮胎/地面是否会产生额外负载。

### 2.4 离线辨识（VOFA 读取 + PC 脚本）

当前适合离线辨识的项目：

| 项目 | 数据 | 结论 |
|---|---|---|
| IMU 零偏、温度系数 | IMU gyro + temperature（静止/扫温） | 适合；当前只有常温零偏，tempco 未拟合 |
| IMU 杆臂位置 | IMU acc + wheel speed/gyro（运动激励） | 适合；已有 `data/1` 记录，Z 仍建议实测 |
| 加速度计尺度/零偏 | 静止多姿态 | 适合；当前 `APP_CHASSIS_ESKF_ACC_SCALE=1.0` 未标定 |
| 舵向预测时延/加速度增益 | 舵角指令/反馈 + CAN/时间戳 | 适合；现已标为 `舵向rls`，可做离线系统辨识；J/B/Fc 由 `lib_rls_steer` 在线 RLS |
| 功率/扭矩常数、初步损耗 | 超容功率 + 电机速度/电流 | 适合离线种子；之后可转功率 RLS |
| 整车摩擦/惯量/质量 | 实际 W + 车体响应 + 姿态 | 可离线做一次，作为整车 RLS 初值；但需要实际 W |
| `CHASSIS_CG_HEIGHT` | 无称重/无法测法向力 | **当前硬件不可可靠辨识**；需机械实测/称重或加传感器 |

> 你写的“辨识”是离线实验；当前表里的 `辨识` 8 项中，IMU 相关项方便；`CHASSIS_CG_HEIGHT` 是唯一明显受硬件限制的项。`APP_STEER_PREDICT_*` 6 项现在标为 `舵向rls`（其中 3 个开关原先在 `优化算法设置`）；它们与 J/B/Fc 的在线 RLS 是同一模块的前置/观测配置。

### 2.5 官方手册

- 轮向：`APP_WHEEL_TORQUE_CONSTANT=0.02`，先用手册值作为功率/整车 RLS 初值；之后可用功率 RLS 或台架/整车数据拟合。
- 舵向：`APP_STEER_TORQUE_CONSTANT=0.741`，先用手册值；后续用功率 RLS/轮组辨识或继续用手册值。
- 建议：任何 RLS 前期先固定 Kt，先验证功率/摩擦模型；等数据充分后再放开 Kt，并检查 Kt 与损耗系数是否共线。

### 2.6 分配器 μ 和质心高度（当前硬件的硬限制）

- `APP_CHASSIS_ALLOC_MU`：摩擦圆系数，不是整车广义摩擦模型 dry/viscous。需要轮胎力/滑移/法向力信息；当前没有称重/轮力，只有 8 电机 + IMU，单独辨识不可靠。建议暂时保持手动，或做专门滑移/极限工况试验；不要和整车广义摩擦混在一起。
- `CHASSIS_CG_HEIGHT`：当前来源标为 `辨识`，但只有 IMU+电机反馈时，载荷转移所需的各轮法向力不可测；建议机械实测/称重或加称重传感器后再辨识。当前 `APP_CHASSIS_ALLOC_LOAD_TRANSFER=1` 用的仍是 0.10 名义值。

## 2.7 两个 RLS 简单封装（功率/舵向，已落地；整车已删除）

文件位于 `app/all_rudder_chassis/lib/`：

| 文件 | 模型/拟合参数（RLS） | 手动填写 |
|---|---|---|
| [lib_rls_power.h](../lib/lib_rls_power.h) | `Kt_w`、`k1`、`k2` | `k3_idle` 自动静态标定、初始物理值、update 门控；超容功率只含 4 轮向 |
| [lib_rls_steer.h](../lib/lib_rls_steer.h) | 4 路舵向各自 `J、B、Fc` | `Kt_steer`、`bias`、初始值；alpha 由调用方差分/滤波提供 |

- 两个模块都用现有 `lib/lib_rls` 求解器，静态分配、无 malloc；库默认 `update_enable=0`。当前由 `app_rls_parameter.h` 配置：功率 RLS 更新=1，舵向 RLS 更新=0（暂搁置）。
- 输入 `valid`/`valid_mask` 由调用方做新鲜度、反馈、激励、打滑/饱和/换向门控；模块不做输入低通和物理判据。
- 已接入 500 Hz 控制任务：每 20ms 调用一次 Update；功率 RLS 更新参数并输出预测，舵向更新暂关；两者都不写回控制参数、不改电机输出。整车 Jz 改为离线辨识（RLS 帧 CH5~12 诊断数据）。
- 已用合成数据做收敛测试：功率 3 参数、整车 x/y/yaw、舵向 4 路 J/B/Fc 均能收敛到真值（测试未写入固件）。

## 3. 当前 RLS VOFA 帧（已加）

`APP_CHASSIS_VOFA_FRAME_RLS=2`，当前 `APP_CHASSIS_VOFA_FRAME_SELECT` 为 `TASK`（本轮任务耗时/栈诊断）；采 RLS 前切到 `RLS`。同一个 67ch/250Hz 串口流，一次只发一帧。

- CH1~4：功率 RLS `Kt_w, k1, k2, k3`（k3 为手动静态项）
- CH5~12：整车 Jz/尺度离线诊断（w_cmd、w_fb、w_imu、w_fwd、Mz_actual、Mz_cmd、w_test_active、w_test_time_s）
- CH14~25：舵向 4 路 `J, B, Fc`（LF/LB/RB/RF）
- CH26：power 更新计数；CH30~33：舵向更新计数
- CH34 power valid；CH36 steer valid_mask；CH37 power frozen；CH39 steer frozen mask
- CH40~43：功率静态标定诊断（`chassis_power_w`、`cal_done`、`cal_count`、`cal_avg_w`）
- CH44~48：功率预测（`predicted_power_w`、`mechanical_wheel_w`、`speed_loss_w`、`copper_loss_w`、`innovation_w`）
- CH65~67：CPU 占用。

功率 RLS 当前发拟合参数、静态标定和预测功率；舵向 RLS 仍只发参数/计数/标志，不发预测值。RLS 实际输入包括 4 轮电流/速度、超容功率、舵电机电流/速度/alpha；整车 RLS 已删除，其数据改为 RLS 帧 CH5~12 的诊断量。

采样与同步：RLS 每 20ms 更新一次；电机、IMU、超容时间戳不同，需确认同步；当前控制任务峰值 CPU 约 70%，RLS 不宜塞进 500Hz 每个周期。

## 4. 建议优先级

1. **功率 RLS**：超容仅测 4 个轮向电机；先固定手册 Kt_w 拟合损耗，再逐步放开 Kt_w。
2. **轮组 RLS**：硬件已齐，先加舵机电流/速度日志和舵向激励，拟合 J/B/Fc，用于舵角预测。
3. **离线辨识**：IMU 零偏/温漂/杆臂、加速度计尺度、舵向时延/增益可先做；用于给 RLS 初值。
4. **整车 RLS**：需要先加实际广义力计算；做加减速/转向激励；后续再加质量/惯量/摩擦；CG 高度/新分配器 μ 暂不作为当前 RLS 目标。
5. **官方手册**：Kt 先维持手册值；等功率 RLS/台架数据足够后再替换。

## 5. 需要你确认

1. 当前 `舵向rls` 已有 6 项（APP_STEER_PREDICT_*），8 个整车参数仍标 `rls`；是否把 `rls` 改名为 `整车rls`，并新增 `功率rls` 来源标签？`功率rls` 目前没有宏参数行。
2. 轮向 Kt 是否按“先手册、后功率 RLS”执行；舵向 Kt 继续用手册值，还是由舵向/台架单独辨识？
3. `CHASSIS_CG_HEIGHT` 是否接受“当前无称重无法可靠辨识”，先机械实测/称重；或者后续加称重传感器？
4. `APP_CHASSIS_ALLOC_MU` 是否先保持手动，不和整车广义摩擦 RLS 混在一起？
5. RLS VOFA 帧当前只发拟合参数/计数/标志；是否需要把输入量（4 轮电流/速度、超容功率、实际 W、IMU/舵向输入）也加入帧，便于核对拟合？

## 6. 参考

- 参数来源表：[parameter_source_table.md](parameter_source_table.md)
- 参数来源/RLS 详细文档：[parameter_sources_and_rls.md](parameter_sources_and_rls.md)
- 控制帧/电机反馈：[app_chassis.c](../app_chassis/app_chassis.c)
- 电机反馈结构：[drv_djimotor_broadcast.h](../../../drv/drv_motor/drv_djimotor_broadcast/drv_djimotor_broadcast.h)
- 超容反馈结构：[drv_super_cap_yq2027.h](../../../drv/drv_super_cap_yq2027/drv_super_cap_yq2027.h)
- 之前 CPU 占用分析：[data/3/analysis_cpu/report.md](../../../../data/3/analysis_cpu/report.md)
