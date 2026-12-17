# robot_def.h / app_parameter.h / app_rls_parameter.h 参数来源与 RLS 辨识依赖

> 基线：`app/all_rudder_chassis/robot_def.h`、`app/all_rudder_chassis/app_parameter.h`、`app/all_rudder_chassis/app_rls_parameter.h`，2026-12-17 当前代码。
>
> 本文只做参数台账和 RLS 依赖说明，不改控制代码。来源判断以代码注释、原有标定/辨识记录为依据；没有明确证据的项标记为 `CONFIRM`（需要机械/整车侧确认），不做猜测。
>
> 覆盖核对：`robot_def.h` 的 74 个 `#define`、`app_parameter.h` 的 152 个 `#define`、`app_rls_parameter.h` 的 29 个 `#define`（均含 include guard）已逐项核对；参数表不含 3 个 include guard，共 252 项。
>
> 需要逐项填写“来源”的扁平表见 [parameter_source_table.md](parameter_source_table.md)（252 项，来源已填并按来源分区），同内容 CSV 见 [parameter_source_table.csv](parameter_source_table.csv)；当前硬件下的数据/RLS 可用性见 [rls_plan_and_data_analysis.md](rls_plan_and_data_analysis.md)；调参顺序、激励工况和脚本见 [tuning_guide.md](tuning_guide.md)。

## 0. 分类标签

| 标签 | 含义 |
|---|---|
| `SW` | 从 SolidWorks / 机械 3D 数模直接得到（2026-12-16 已按用户确认项更新） |
| `MEAS` | 实测/标定/数据拟合（称重、静态标定、杆臂拟合、电流/速度反馈等） |
| `HW` | 电机/传感器/板级/接线/协议或电机/传感器手册 |
| `RLS` | 明确留给 RLS 辨识的参数（当前是占位值） |
| `RLS?` | 可能是 RLS/在线辨识目标，需确认是否纳入 |
| `TUNE` | 手动调参、经验值、历史车/旧车迁移 |
| `CFG` | 功能开关、通信/遥测/模式选择 |
| `CONST` | 物理常数、单位换算、纯派生值 |
| `UNUSED` | 当前代码没有使用（保留/历史） |
| `CONFIRM` | 来源不明确，需要确认 |

目前两个文件里**明确写“后续辨识”**的 RLS 占位参数只有：

- `APP_CHASSIS_YAW_INERTIA` = 0
- `APP_CHASSIS_FRIC_X_DRY_N` / `Y_DRY_N` / `MZ_DRY_NM` / `X_VISCOUS` / `Y_VISCOUS` / `MZ_VISCOUS` = 0

其余 `APP_CHASSIS_QP_MU`、`APP_WHEEL_TORQUE_CONSTANT`、`CHASSIS_CG_HEIGHT`、`CHASSIS_IMU_GYRO_BIAS_TEMPCO_*` 等，是**可能需要 RLS/拟合/标定，但当前主要是手动值或占位**，下面单独列出。

---

## 1. 机械/SolidWorks 来源确认（2026-12-16）

用户已确认以下参数来源为 SolidWorks：`CHASSIS_HALF_LEN`、`CHASSIS_HALF_WIDTH`、`CHASSIS_WHEEL_RADIUS`、`APP_WHEEL_GEAR_RATIO`、`APP_STEER_GEAR_RATIO`、`CHASSIS_IMU_*_AXIS`、`APP_CHASSIS_MASS_*`。

来源确认：`CHASSIS_CG_HEIGHT` 已按你的要求标为 `辨识`（不是 SW；当前无称重，不能可靠辨识，见数据可用性分析）；`CHASSIS_IMU_POS_*` 不是 SW，已有 `data/1` 杆臂拟合值。下表列出确认结果和剩余数值问题。

| 参数 | 当前值 | 现有证据/备注 | 确认结果/剩余问题 |
|---|---:|---|---|
| `CHASSIS_HALF_LEN` / `CHASSIS_HALF_WIDTH` | 0.1535 / 0.1535 m | 注释为“车轮组回转中心到车体中心”；历史备份里写车体正方形 307.02 mm，半边长 153.51 mm | SW 已确认；当前 0.1535；历史机械 0.15351 仅作精度核对 |
| `CHASSIS_WHEEL_RADIUS` | 0.05025 m | 注释 TODO 实测轮径；历史备份写机械外径 105 mm（半径 0.0525），又曾按 7% 尺度试过 0.053846 | SW 已确认；当前 0.05025；历史备份的 105mm/0.0525 与 0.053846 是旧记录，仅作 7% 尺度排查线索 |
| `CHASSIS_CG_HEIGHT` | 0.10 m | 注释 TODO 实测质心高度；当前用于 QP 载荷转移 | 非 SW；已改标 `辨识`；当前无称重不能可靠辨识，仍暂按 0.10 |
| `CHASSIS_IMU_X_AXIS_X`、`CHASSIS_IMU_X_AXIS_Y`、`CHASSIS_IMU_X_AXIS_Z`、`CHASSIS_IMU_Y_AXIS_X`、`CHASSIS_IMU_Y_AXIS_Y`、`CHASSIS_IMU_Y_AXIS_Z`、`CHASSIS_IMU_Z_AXIS_X`、`CHASSIS_IMU_Z_AXIS_Y`、`CHASSIS_IMU_Z_AXIS_Z` | x=(1,0,0)，y=(0,-1,0)，z=(0,0,-1) | 注释为 IMU 相对底盘绕 x 转 180°；安装矩阵口径 | SW 已确认 |
| `CHASSIS_IMU_POS_X`、`CHASSIS_IMU_POS_Y`、`CHASSIS_IMU_POS_Z` | -0.047 / +0.147 / +0.093 m | 注释为轮速正解 + IMU 杆臂拟合；`data/1/analysis/lever_arm_2026-12-14.md`；z 段间波动大 | 非 SW（未选）；X/Y 为杆臂拟合；Z 建议实测 |
| `APP_WHEEL_GEAR_RATIO` | 268/17 ≈ 15.7647 | 注释“自研减速箱” | SW 已确认 |
| `APP_STEER_GEAR_RATIO` | 1.0 | 注释“GM6020 直驱” | SW 已确认 |
| `APP_CHASSIS_MASS_LF`、`APP_CHASSIS_MASS_LB`、`APP_CHASSIS_MASS_RB`、`APP_CHASSIS_MASS_RF`、`APP_CHASSIS_MASS_ALL` | 每轮 3.5 kg，总 14 kg | 注释“四轮静态质量分布，总质量 14kg”；当前用于质量前馈和静态 N 回退 | SW 已确认；3.5 kg/轮、总 14 kg 来自 SW 质量属性；称重尚未接入 |
| `APP_WHEEL_TORQUE_CONSTANT` | 0.02 Nm/A（电机侧） | 注释“当前电机手册值 0.02，不是 M3508 默认 0.3”；轮侧等效约 0.315 Nm/A | 非 SW；手册值/待确认是否做功率 RLS |
| `APP_IMU_GYRO_BIAS_X/Y/Z` | -0.000864 / +0.005120 / -0.001384 rad/s | `data/1/analysis/chassis_calibration_2026-12-14.md`：20~88 s、15.13 ℃ 静止均值；温差 1.88 ℃，温漂未拟合 | 非 SW；MEAS 静标值；后续是否复标/纳入温漂拟合待定 |

> 轮径/尺度仍是下一步 RLS 的高优先级前置项：`lever_arm_2026-12-14.md` 记录了“轮速正解 yaw 比 IMU 陀螺 z 低约 7%”；`data/6` 干净变速旋转/原位小陀螺的 `w_imu/w_fwd3` RMS 比约 **1.09**，说明约 9% 的尺度差仍在。当前轮径来源已确认 SW，但当前代码 0.05025 与历史备份的 105mm/0.0525、0.053846 仍未在数值上统一；9% 需用已知角度旋转标定为 IMU 尺度/有效滚动半径/传动，不能直接改轮径掩盖。这个 9% 会直接影响轮速、Kt/力换算、摩擦/惯量 RLS 的回归量。
>
> 同样，`APP_CHASSIS_ESKF_ACC_SCALE = 1.0` 但 `chassis_calibration_2026-12-14.md` 记录 `abs(acc)≈9.604 m/s²`，`lever_arm_2026-12-14.md` 记录 `abs(acc)≈9.627 m/s²`，加速度计尺度/零偏尚未标定；这也会进入基于加速度/载荷转移的 RLS。

---

## 2. RLS / 辨识目标与依赖的测量数据

这一节是给下一步辨识架构用的：每个目标列出模型、回归量/观测量、需要的测量数据，以及当前数据通路的缺口。

### 2.1 两个文件里已经明确留作 RLS 的参数

| 参数 | 当前值 | 用途/模型 | 依赖的测量数据 | 当前可用性与缺口 |
|---|---:|---|---|---|
| `APP_CHASSIS_YAW_INERTIA` | 0 | 力矩前馈 `ff_inertia_mz = Jz·alpha`；模型 `Mz = Jz·alpha + M_fric + ...` | 实际偏航力矩 `Mz`（电机电流/扭矩 + 舵角 + 轮半径/减速比）、偏航角速度 `w`/角加速度 `alpha`（陀螺或轮速正解）、偏航摩擦 `M_fric`、质量/载荷信息；需要正/反方向、纯自转或近似纯自转激励 | 当前控制 VOFA 有请求/分配 `Mz` 和 `w`，但**没有实测电机电流/扭矩**；电机反馈在固件中可用但未上 VOFA；`w` 存在轮速/陀螺尺度问题（历史约 7%，data/6 约 9%）；温漂未拟合 |
| `APP_CHASSIS_FRIC_X_DRY_N`、`APP_CHASSIS_FRIC_Y_DRY_N`、`APP_CHASSIS_FRIC_MZ_DRY_NM` | 0 | 车体广义库仑摩擦模型：`F_fric_x = Fc_x·sign(vx)`、`F_fric_y = Fc_y·sign(vy)`、`M_fric_z = Fc_z·sign(w)`；**仅保留给 RLS 模型/初值，已从 PID 前馈移除** | 实际广义力 `W`（或逐轮电流/扭矩换算）、车体系 `vx/vy/w`、加速度 `ax/ay/alpha`、质量/惯量、坡度/重力前馈、法向力 `N`；低速/匀速/滑行/双向激励以分离 dry 与 viscous | 当前控制 VOFA 有请求/分配 `W`、`vx/vy/w`、`acc_filt`、`N`；**没有实测 `W`/逐轮电流扭矩**；质量/轮径已确认 SW；CG 与约 9% 尺度差仍待确认；负载/坡度项需扣除 |
| `APP_CHASSIS_FRIC_X_VISCOUS`、`APP_CHASSIS_FRIC_Y_VISCOUS`、`APP_CHASSIS_FRIC_MZ_VISCOUS` | 0 | 车体广义粘滞摩擦模型：`B_x·vx`、`B_y·vy`、`B_z·w`；**仅保留给 RLS 模型/初值，已从 PID 前馈移除** | 与上同；需要**多速度段**（低速到中高速）、正反向、匀速段，避免与 dry/质量/偏置共线 | 当前缺少实际力矩和可靠尺度；建议先解决轮径/陀螺尺度、加速度尺度后再拟合 |

> 当前代码的摩擦参数是**车体广义（3 轴）**，不是旧半舵文档里的“逐轮滚动阻力 `(Fc,B,bias)`”。下一步若做逐轮 RLS，需要新增/替换参数和逐轮前馈通道；具体见 §2.3。

### 2.2 当前是手动/占位、但可能需要 RLS/拟合/系统辨识的参数

| 参数 | 当前值 | 可能模型/用途 | 依赖的测量数据 | 当前可用性与缺口 |
|---|---:|---|---|---|
| `APP_CHASSIS_QP_MU` | 0.7 | QP 摩擦约束 `abs(F_i) ≤ μ·N_i`；当前是全局 μ，作用到 4 轮 | 逐轮实际轮胎力/驱动力、法向力 `N_i`、轮速/车体速度、滑移率/侧偏、舵角、`conf`、电机电流/扭矩；滑移/打滑或大力制动/转向试验 | 当前有模型 N、conf、请求 W 和分配结果；**没有实测轮胎力/逐轮电流扭矩**；称重未接入；若按全局 μ 做 RLS，需要先决定用轮速-IMU 差、滑移率还是最大力标定 |
| `APP_WHEEL_TORQUE_CONSTANT` | 0.02 Nm/A | 电机反馈电流→扭矩；也可作功率模型中的 Kt；`control.md` 提到“RLS 功率-拟合轮向电机扭矩常数” | 实测电机电流/功率、转速、母线/超容输入功率、电压、温度；功率模型只对 4 个轮向：`P = Kt_w·Σ(I·ω) + k1Σabs(ω) + k2ΣI² + k3`；需要台架或整车恒速/加减速工况 | 超容反馈 `chassis_power_w`/`referee_power_w`/`chassis_power_limit_w` 在固件中有，**当前控制 VOFA 未记录**；逐轮电机 `current/torque/speed/temperature` 在固件中可用（`g_chassis_wheel_data`），也未上 VOFA；旧 `other/rls_底盘接入分析.md` 是半舵版、当时没有功率源，本次全舵要按超容重新设计 |
| `CHASSIS_CG_HEIGHT` | 0.10 m | 载荷转移 `ΔN = m·a·h/(2·L或T)`；当前 `APP_CHASSIS_QP_LOAD_TRANSFER=1` 使用 | 4 轮实测支持力（称重传感器）与 `ax/ay`、质量；当前无称重不能可靠辨识；需要加速/制动/转向工况 | **称重驱动当前未接入**；app 现用 4 轮标称质量 × g 生成 `fn_static`（`fn_static_valid=1`），当前 N 仍只是名义质量+CG 模型；因此现在不能用现有 N 反推 CG；需先接入称重 |
| `APP_CHASSIS_MASS_LF`、`APP_CHASSIS_MASS_LB`、`APP_CHASSIS_MASS_RB`、`APP_CHASSIS_MASS_RF`、`APP_CHASSIS_MASS_ALL` | 每轮 3.5 kg，总 14 kg | 质量/重力前馈、静态 N 回退、载荷转移；潜在有效质量 RLS | 4 轮静载/称重、整车称重、加速度/力激励；若用 RLS，需要实际 W 加速度 | 当前无称重输入；质量来源已确认 SW（3.5/轮、总 14kg）；称重/载荷仍可作 RLS 校验；RLS 质量需先有实测力矩/加速度 |
| `CHASSIS_IMU_GYRO_BIAS_TEMPCO_X`、`CHASSIS_IMU_GYRO_BIAS_TEMPCO_Y`、`CHASSIS_IMU_GYRO_BIAS_TEMPCO_Z` | 0 | 陀螺零偏温漂 `b(T)=b0+tc·(T-Tref)`；可与 `CHASSIS_IMU_GYRO_BIAS_*`、`APP_IMU_TEMP_REF_C` 配套 | 静止/准静态陀螺原始值 + IMU 温度，长时自热（建议 30~60 min，温差 >3 ℃）；或在线 ESKF 估计 | 当前 `APP_IMU_BIAS_EST_DISABLE=1` 冻结零偏；现有标定仅 1.88 ℃ 温差，报告明确未拟合 tempco；IMU 温度在 BMI088 驱动中可得但当前未上控制 VOFA |
| `APP_CHASSIS_ESKF_ACC_SCALE` | 1.0 | 加速度计量测尺度；当前未标，静态 `abs(acc)` 约 9.60~9.63，约为 1g 的 0.98 | 静止已知重力（多姿态）、加速度计零偏/尺度；或和 RLS 一起做尺度校正 | 当前没有标定值；`data/1` 记录未标；它会影响载荷转移/质量/力 RLS；建议先做静态加速度标定 |
| `APP_CHASSIS_IMU_GYRO_BIAS_X/Y/Z` | 静标值 | 陀螺常零偏；当前 `APP_IMU_BIAS_EST_DISABLE=1` 使用离线值 | 静止段陀螺均值 + 温度；数据/1 已有 | 已有标定；不是 RLS；若打开在线零偏估计则变成 ESKF 状态，不是 RLS |
| `CHASSIS_IMU_POS_X`、`CHASSIS_IMU_POS_Y`、`CHASSIS_IMU_POS_Z` | 杆臂拟合 | 加速度计杆臂补偿；不是 RLS，是数据最小二乘拟合 | 机体系加速度、陀螺、轮速正解/原点加速度、roll/pitch 激励 | 已有 `data/1/analysis/lever_arm_2026-12-14.md`；z 不稳定、建议实测高度；和轮速/陀螺尺度问题耦合 |
| `APP_STEER_PREDICT_DELAY_S` | 0.004 s | 舵向预测延迟；代码注释 TODO“用新数据拟合” | 舵角指令/反馈、轮速/舵速、时间戳、CAN/控制周期、阶跃响应 | 系统辨识/时延测量，不是 RLS；当前数据没有专门用于它的阶跃试验 |
| `APP_STEER_PREDICT_ACCEL_GAIN` | 1.0 | 舵向加速度预测模型系数 | 舵角/角速度/角加速度、时间戳、阶跃/正弦激励 | 目前手动初值；可做系统辨识，不是当前 RLS |
| `APP_CHASSIS_QP_LOAD_TRANSFER` | 1 | 是否用加速度做载荷转移；依赖 `CHASSIS_CG_HEIGHT` 和 `mass` | 见 CG/质量项 | 纯开关；当前打开；质量已确认 SW，CG/称重仍待确认 |

### 2.3 当前两个文件里没有、下一步 RLS 架构成熟时可能要新增的参数

| 候选新参数 | 模型/用途 | 依赖的测量数据 | 现状/建议 |
|---|---|---|---|
| 逐轮滚动阻力 `Fc_i`、`B_i`、`bias_i` | 旧半舵 RLS 文档的逐轮模型：`(τ_L+τ_R)/R = m_eff·a + Fc·sign(v) + B·v + bias`；Fc/B 做前馈，bias 只诊断 | 逐轮电机实测 `current/torque/speed`、轮速/加速度、车体加速度；舵角/速度差门控；双向多速度段 | 当前固件逐轮 `g_chassis_wheel_data` 已有电流/扭矩/温度/速度，但未上 VOFA；当前参数文件只有车体广义 Fric_x/y/mz，若走逐轮 RLS 需要新参数和映射 |
| 功率模型 `k1`、`k2`、`k3`（及可能 Kt） | `P = Στ·ω + k1Σabs(ω) + k2Στ² + k3`；功率预测/限幅/超容管理 | 实测 4 轮功率（超容 `chassis_power_w`；或裁判/功率模块）、4 轮 τ、ω、电压/电流、温度；舵向电流/速度不进入功率模型；需要足够转速/力矩激励 | 当前 QP 无功率约束；超容反馈已有功率字段但还不在控制 VOFA；建议先加功率日志，再做 k1/k2/k3 辨识。注意功率模型是经验模型，不是电机扭矩常数的直接替代；Kt 误差会与 k1/k2 混淆 |
| 舵向轴摩擦 `Fc_steer`、`B_steer` | `τ = Fc + B·abs(ω)`，舵向摩擦前馈/诊断 | 舵向电流/电压、舵向速度/角度、温度、正反双向扫描 | 当前转向参数只有 PID，没有舵向摩擦参数；舵电机电流/速度在固件中可用，但未上 VOFA；需要单独的扫描/门控 |
| 实际逐轮力/广义力 | `W_actual` 由电机电流/扭矩、舵角、轮半径/减速比换算；RLS 的观测量应优先用实测，不用 PID 输出/请求 W | 逐轮电流/扭矩/温度、舵角、轮速；轮径/减速比/Kt 必须先统一 | 当前控制 VOFA 的 `CH25~40` 是分配输出，不是实测；这是当前 RLS 的最大缺口之一 |

### 2.4 当前测量数据 inventory（为下一步日志/RLS 架构）

| 信号 | 固件来源 | 当前控制 VOFA（CONTROL） | 当前观测器 VOFA（OBSERVER） | 对 RLS 的状态 |
|---|---|---|---|---|
| 请求/分配广义力 W=(Fx,Fy,Mz) | `AppDrvLibChassisForceCtrlData_s`（请求 W）+ `AppDrvLibChassisAllocatorData_s`（分配结果） | CH1~3；CH25~40 分配力矩/侧向力 | 不直接有 | 可用作控制参考；**不是实测 W**，摩擦/惯量 RLS 的 y 不能用它替代实测 |
| 逐轮驱动电机转速/电流/扭矩/温度 | `g_chassis_wheel_data`（`DrvDJIMotorBroadcastData_s`） | 不直接有 | 只有轮速正解 CH32~35 等；无电流/扭矩/温度 | 固件可用，**需加日志**；Kt/方向/轮径要先确认 |
| 舵向角度 | `g_steer_joint_rad`、`obs` | CH21~24（分配用预测舵角） | CH36~39（实测舵角） | 可用；注意控制和观测的“预测/实测”含义不同 |
| 舵向转速/电流/温度 | `g_chassis_steer_data` / `g_steer_current` 等 | 不直接有 | 未全部记录 | 固件可用，需加日志；用于舵向摩擦/预测辨识 |
| 车体 vx/vy/w | `ForceCtrlData`、ESKF | CH7~9 | 有 | 可用；`w` 受轮径/陀螺尺度影响 |
| 车体加速度 ax/ay | ESKF `acc_filt` | CH56~57 | CH21~23 | 可用；`APP_CHASSIS_ESKF_ACC_SCALE=1.0`，尺度未标 |
| IMU 机体系 gyro / acc | BMI088 + preproc/ESKF | 不直接有（只 acc_filt） | CH58~63 | 固件可用，需加日志；温漂/尺度待标定 |
| IMU 温度 | BMI088 驱动 `temperature` | 不直接有 | 不直接有 | 固件可用，需加日志；用于 tempco RLS |
| 4 轮法向力 N | `obs.fn_dynamic` / 控制模块 | CH13~16 | CH40~47（静态/动态） | 当前静态 N = 4 轮标称质量 × g（`fn_static_valid=1`），不是实测；做 CG/载荷/μ RLS 前需接入称重 |
| 4 轮静态称重 Fn_static | `obs.fn_static`（app 当前 = 标称质量 × g） | 不直接有 | CH40~43（当前有效） | **称重驱动未接入**；当前是 SW 质量推算，不是实测 |
| 超容功率/能量 | `g_super_cap_data`：`chassis_power_w`、`referee_power_w`、`chassis_power_limit_w`、`cap_energy_percent` | 不直接有 | 不直接有 | 固件可用，需加日志；这是功率 RLS/功率限幅的关键 y；旧半舵文档“没有功率源”在当前全舵不再成立 |
| 电机/舵机温度 | `DrvDJIMotorBroadcastData_s.temperature` | 不直接有 | 不直接有 | 固件可用；可用于热模型/限幅 |
| 实际广义力 / 逐轮轮胎力 | 由逐轮电流/扭矩 + 舵角 + 几何换算 | 当前没有 | 当前没有 | 需要新建/计算并记录；是摩擦/质量/惯量 RLS 的实测 y |
| 轮速/陀螺尺度 | 轮速、IMU | 有车体速度，无逐轮速 | 有部分轮速正解 | **轮速/陀螺尺度问题待解决（历史约 7%，data/6 约 9%）**；会污染速度/力矩/摩擦/惯量 RLS |
| 加速度计尺度/零偏 | 静止已知 g | 只有处理后的 acc | 有 acc | 目前 1.0 手动；需静态标定 |
| 系统任务 CPU/时间 | CH65~67（已加） | CH65~67 | 同 | 对 RLS 计算预算有用，不是模型观测量 |

> 当前控制帧 CH25~40 是**分配器算出的指令量**，不是电机实测；CH21~24 是“分配用舵角”（可能含预测），观测器帧 CH36~39 才是实测舵角。做 RLS 时请明确日志列的物理含义，避免把控制量当测量量。
>
> 当前 CONTROL 帧 67ch、250Hz 已接近 UART 带宽；如果给 RLS 增加大量信号，建议规划一个独立的低/中速 RLS 日志帧，或降低发送率/分时发送，而不是无限扩控制帧。

### 2.5 开始 RLS 前建议先解决的尺度/标定问题

1. **轮径/陀螺 z 尺度不一致**：`lever_arm_2026-12-14.md` 记录轮速正解 yaw 比 IMU gyro z 低约 7%；`data/6` 干净变速旋转/原位小陀螺仍见约 9% 尺度差。轮径/减速比来源已确认 SW，但当前 0.05025 与历史备份 105mm/0.0525、0.053846 仍未统一。先用标定确认陀螺尺度/有效滚动半径，再谈摩擦/惯量/功率 RLS；否则 Kt、Fc、B、J 都会被尺度带偏。
2. **加速度计尺度/零偏**：当前 `APP_CHASSIS_ESKF_ACC_SCALE=1.0`，静态 `abs(acc)` 约 9.60~9.63 m/s²；先做静态多姿态标定，再用于载荷转移/质量/力 RLS。
3. **陀螺温漂**：当前只有 15.13 ℃ 常零偏、tempco=0；`APP_IMU_BIAS_EST_DISABLE=1` 冻结。若要做长时间 yaw 惯量/摩擦 RLS，建议 30~60 min 自热扫温（>3 ℃）或打开在线零偏估计。
4. **Kt/功率换算**：`APP_WHEEL_TORQUE_CONSTANT=0.02` 是手动/手册值；功率模型和逐轮扭矩反馈都依赖它。若要 RLS 功率/Kt，需要超容功率日志 + 电机电流/转速同步日志。
5. **称重/质量/CG**：当前称重驱动未接入；`fn_static` 已由 4 轮标称质量 × g 计算并置有效，但不是实测。质量来源已确认 SW（3.5 kg/轮、总 14kg）；CG 0.10 m 仍待确认（非 SW）。做载荷转移/μ/质量 RLS 前，先把称重接入或确定 CG 来源。
6. **总量功率/功率源**：当前 QP 无功率约束；超容反馈已有 `chassis_power_w`/`referee_power_w`，但控制 VOFA 未记录；若下一步要功率 RLS 或功率限幅，建议先把功率/电机电流/转速日志补上，并明确 `chassis_power_w`、`referee_power_w`、`chassis_power_limit_w` 的用法。
7. **RLS 模型选择**：当前 `APP_CHASSIS_FRIC_*` 是**车体广义摩擦**；旧 `other/rls_底盘接入分析.md` 是**逐轮滚动阻力**模型。两者观测量、参数数量和几何假设不同，下一步应先决定做哪一种，或者两者并行但用途分开。
8. **功率模型参数**：当前两个参数文件没有功率模型 `k1/k2/k3`；旧半舵文档的功率 RLS 需实测输入功率，当前全舵有超容功率反馈，已用于功率 RLS 拟合；VOFA RLS 帧目前只发拟合参数，不把功率本身发出。`control.md` 的功率约束/超容能量管理还需要新的功率参数和 QP 行。

---

## 3. robot_def.h 全量参数清单

> 除 `__ROBOT_DEF_H` include guard 外，下面覆盖当前文件的全部 `#define`。历史值（如 0.15351、0.053846）仅作为确认线索，不冒充当前代码值。

| 参数 | 当前值 | 来源 | 证据/说明 | RLS/待确认 |
|---|---:|---|---|---|
| `CHASSIS_HALF_LEN`、`CHASSIS_HALF_WIDTH` | 0.1535 / 0.1535 | `SW` | 车轮组回转中心到车体中心；历史备份写 307.02 mm 正方形/2=0.15351；SW 已确认 | 来源已确认；当前 0.1535 与历史 0.15351 精度核对 |
| `CHASSIS_WHEEL_RADIUS` | 0.05025 | `SW` | 来源 SW 已确认；历史备份的机械外径 105 mm=0.0525、试验 0.053846 是旧记录；轮速/陀螺尺度未解（data/6 约 9%） | 来源已确认；约 9% 尺度仍需标定 |
| `CHASSIS_CG_HEIGHT` | 0.10 | `辨识`/`RLS?` | 注释 TODO 实测；`ControlNormalForceUpdate` 载荷转移使用；用户已改标辨识 | 非 SW；无称重时当前硬件不能可靠辨识，仍暂按 0.10 |
| `CHASSIS_IMU_X_AXIS_X`、`CHASSIS_IMU_X_AXIS_Y`、`CHASSIS_IMU_X_AXIS_Z`、`CHASSIS_IMU_Y_AXIS_X`、`CHASSIS_IMU_Y_AXIS_Y`、`CHASSIS_IMU_Y_AXIS_Z`、`CHASSIS_IMU_Z_AXIS_X`、`CHASSIS_IMU_Z_AXIS_Y`、`CHASSIS_IMU_Z_AXIS_Z` | (1,0,0),(0,-1,0),(0,0,-1) | `SW` | 注释：IMU 相对底盘绕 x 180°，z 朝下；SW 已确认 | 来源已确认 |
| `CHASSIS_IMU_POS_X`、`CHASSIS_IMU_POS_Y`、`CHASSIS_IMU_POS_Z` | -0.047 / +0.147 / +0.093 | `MEAS`（拟合） | `data/1/analysis/lever_arm_2026-12-14.md`；z 段间波动大，建议实测高度；用户未选 SW | 非 RLS；非 SW；z 是否实测待定 |
| `yaw_hole_encoder_max`、`yaw_hole_encoder_min` | -2.28993287 / -2.72376823 | `MEAS`（标定） | 与云台共用的过洞最远点读数；`ROBOT_WRAP_PI`/`YAW_HOLE_MID` 计算 | 标定值，非 SW |
| `ROBOT_WRAP_PI`、`YAW_HOLE_MID`、`chassis_gimbal_offset` | 宏/约 -2.50685 | `CONST`/`MEAS` | 由 yaw 读数派生；`chassis_gimbal_offset = YAW_HOLE_MID` | 派生；非 RLS |
| `MOTOR_STEER_LF_OFFSET`、`MOTOR_STEER_LB_OFFSET`、`MOTOR_STEER_RB_OFFSET`、`MOTOR_STEER_RF_OFFSET` | 2.63921404 / 0.685689449 / 4.6947484 / 1.55929148 | `MEAS`（标定） | 舵向机械零位；装配/标定 | 标定值，非 SW |
| `MOTOR_STEER_LF_DIR`、`MOTOR_STEER_LB_DIR`、`MOTOR_STEER_RB_DIR`、`MOTOR_STEER_RF_DIR`、`MOTOR_WHEEL_LF_DIR`、`MOTOR_WHEEL_LB_DIR`、`MOTOR_WHEEL_RB_DIR`、`MOTOR_WHEEL_RF_DIR` | 舵 -1/-1/-1/-1；轮 +1/+1/+1/+1 | `HW` | 注释：GM6020 输出轴朝下，世界系逆时针为正；轮向实测四轮 NORMAL | 接线/装配方向，非 SW |
| `CHASSIS_IMU_GYRO_BIAS_X`、`CHASSIS_IMU_GYRO_BIAS_Y`、`CHASSIS_IMU_GYRO_BIAS_Z` | -0.000864 / +0.005120 / -0.001384 | `MEAS`（静标） | `data/1/analysis/chassis_calibration_2026-12-14.md`：20~88 s，15.13 ℃，温差 1.88 ℃ | 已标定；非 RLS（除非做在线零偏） |
| `CHASSIS_IMU_GYRO_BIAS_TEMPCO_X`、`CHASSIS_IMU_GYRO_BIAS_TEMPCO_Y`、`CHASSIS_IMU_GYRO_BIAS_TEMPCO_Z` | 0 | `RLS?`/`MEAS?` | 报告明确未拟合；需 >3 ℃ 自热或温度回归 | 建议热测试；未标 |
| `CHASSIS_IMU_TEMP_REF_C` | 15.13 | `MEAS` | 上述静标平均温度 | 非 RLS |
| `CHASSIS_IMU_SPI`、`CHASSIS_IMU_CS_ACCEL`、`CHASSIS_IMU_CS_GYRO`、`CHASSIS_IMU_INT_ACCEL`、`CHASSIS_IMU_INT_GYRO` | SPI_BMI088 / GPIO_* | `HW` | 板级 SPI/片选/中断引脚 | 硬件连接；非 SW |
| `APP_CHASSIS_COMM_CAN`、`APP_CHASSIS_YAW_CAN`、`APP_CHASSIS_WHEEL_CAN`、`APP_CHASSIS_STEER_CAN` | CAN_2 / CAN_2 / CAN_1 / CAN_3 | `HW` | 注释：三条总线分配；换线只改这里 | 接线；非 SW |
| `APP_WHEEL_ID_LF`、`APP_WHEEL_ID_LB`、`APP_WHEEL_ID_RB`、`APP_WHEEL_ID_RF`、`APP_STEER_ID_LF`、`APP_STEER_ID_LB`、`APP_STEER_ID_RB`、`APP_STEER_ID_RF` | 1/2/3/4；1/2/3/4 | `HW` | 电机 ID 与旧全舵车一致 | 接线/电调 ID；非 SW |
| `APP_WHEEL_TORQUE_CONSTANT` | 0.02 Nm/A（电机侧） | `HW`/`RLS?` | 注释“当前电机手册值，不是 M3508 默认 0.3”；轮侧约 0.315 Nm/A；影响反馈扭矩/功率/摩擦 RLS | 需确认是否功率 RLS 目标；Kt 误差会进入 Fc/B/J |
| `APP_STEER_TORQUE_CONSTANT` | 0.741 Nm/A | `HW` | GM6020 反馈电流→扭矩用；发送为电压控制 | 手册值；非 RLS（可另行标定） |
| `APP_WHEEL_GEAR_RATIO` | 268/17 ≈ 15.7647 | `SW` | 自研减速箱；影响轮速/轮缘力换算；SW 已确认 | 来源已确认 |
| `APP_STEER_GEAR_RATIO` | 1.0 | `SW` | GM6020 直驱；SW 已确认 | 来源已确认 |
| `APP_CHASSIS_MASS_LF`、`APP_CHASSIS_MASS_LB`、`APP_CHASSIS_MASS_RB`、`APP_CHASSIS_MASS_RF`；`APP_CHASSIS_MASS_ALL` | 3.5 各 / 14.0 合计 | `SW` | 来源 SW 已确认；质量前馈、静态 N 回退、载荷转移使用；`MASS_ALL` 为求和派生；称重未接入 | 来源已确认；称重/RLS 校验待做 |
| `APP_CHASSIS_YAW_INERTIA` | 0 | `RLS` | 注释“先给 0，后续辨识/称重后填”；`ff_inertia_mz = Jz·alpha` | 明确 RLS；见 §2.1 |
| `APP_CHASSIS_FRIC_X_DRY_N`、`APP_CHASSIS_FRIC_Y_DRY_N`、`APP_CHASSIS_FRIC_MZ_DRY_NM` | 0 | `RLS` | 注释“仅 RLS 模型/初值；已从 PID 前馈移除”；车体广义库仑摩擦模型 | 明确 RLS；见 §2.1 |
| `APP_CHASSIS_FRIC_X_VISCOUS`、`APP_CHASSIS_FRIC_Y_VISCOUS`、`APP_CHASSIS_FRIC_MZ_VISCOUS` | 0 | `RLS` | 注释同上；车体广义粘滞摩擦模型 | 明确 RLS；见 §2.1 |

---

## 4. app_parameter.h 全量参数清单

> 除 `__APP_PARAMETER_H` include guard 外，覆盖当前文件的全部 `#define`。`TUNE` 中的“旧车/旧半舵”依据是代码注释；多数 PID 尚未在当前全舵重新标定。

| 参数 | 当前值 | 来源 | 证据/说明 | RLS/待确认 |
|---|---:|---|---|---|
| `APP_CHASSIS_LOG_BUF_SIZE`、`APP_CHASSIS_MS_TO_S` | 20 / 0.001 | `CFG`/`CONST` | 日志缓冲；ms→s 单位换算 | 非 RLS |
| `APP_IMU_DAEMON_RELOAD_MS`、`APP_IMU_SPI_TIMEOUT_MS` | 20 / 10 | `TUNE`/`CFG` | daemon/SPI 超时；按系统时序设 | 非 RLS |
| `APP_IMU_ACC_RANGE`、`APP_IMU_ACC_BWP`、`APP_IMU_ACC_ODR`、`APP_IMU_GYRO_RANGE`、`APP_IMU_GYRO_CONF`、`APP_IMU_WORK_MODE`、`APP_IMU_SPI_MODE` | BMI088 量程/ODR/模式枚举 | `HW`/`CFG` | BMI088 驱动/传感器配置；注释为当前配置 | 传感器配置；非 RLS |
| `APP_IMU_Q_ATT`、`APP_IMU_Q_BG`、`APP_IMU_R_ACC`、`APP_IMU_P0_ATT`、`APP_IMU_P0_BG` | 1e-5 / 0 / 4e-2 / 0 / 0 | `TUNE` | 6 状态 IMU ESKF 噪声/初值；`P0=0` 使用模块默认；`Q_BG=0` 与冻结零偏一致 | 手动/滤波器调参；非 RLS |
| `APP_IMU_BIAS_EST_DISABLE` | 1 | `CFG`/`TUNE` | 1=冻结零偏（用离线标定）；0=在线估零偏；当前用离线值 | 非 RLS；若改在线，属于 ESKF 状态估计 |
| `APP_IMU_DT_MAX_S`、`APP_IMU_TEMP_LPF_ALPHA`、`APP_IMU_GYRO_GATE` | 0.01 / 0.01 / 1.5 | `TUNE` | 6 状态 ESKF 的 dt 上限、温度低通、加速度门控 | 手动 |
| `IMU_TILT_ABNORMAL_DEG`、`IMU_TILT_ABNORMAL_RAD` | 45 / DEG_TO_RAD(45) | `TUNE`/`CONST` | 大角度异常阈值；`RAD` 由 `DEG` 派生 | 安全阈值；非 RLS |
| `APP_CHASSIS_CONTROL_OBS_INDEPENDENT`、`APP_CHASSIS_CONTROL_OBS_FUSED`、`APP_CHASSIS_CONTROL_OBS_SOURCE` | 0 / 1 / FUSED | `CFG` | 控制反馈用独立 IMU 还是 6+n 融合；当前 FUSED | 模式选择；非 RLS |
| `APP_CHASSIS_OBS_FEEDBACK_TIMEOUT_US` | 100000 | `TUNE`/`CFG` | 反馈新鲜度窗口；超时轮不参与观测器/正解 | 超时/安全配置 |
| `APP_CHASSIS_ESKF_Q_ATT`、`APP_CHASSIS_ESKF_Q_V`、`APP_CHASSIS_ESKF_Q_W`、`APP_CHASSIS_ESKF_Q_C` | 1e-5 / 2.5e-3 / 1e-3 / 2e-3 | `TUNE` | 6+n 融合 ESKF 过程噪声（单位见注释） | 手动调参；非 RLS |
| `APP_CHASSIS_ESKF_R_ACC`、`APP_CHASSIS_ESKF_R_WHEEL_DRIVE`、`APP_CHASSIS_ESKF_R_WHEEL_LATERAL`、`APP_CHASSIS_ESKF_R_GYRO_W`、`APP_CHASSIS_ESKF_R_CONF` | 4e-2 / 2.5e-3 / 6.4e-3 / 4e-5 / 1e-3 | `TUNE` | 量测噪声；轮速项实际按 conf/score 缩放 | 手动；可由残差统计再调，但不是当前 RLS |
| `APP_CHASSIS_ESKF_P0_ATT`、`APP_CHASSIS_ESKF_P0_V`、`APP_CHASSIS_ESKF_P0_W`、`APP_CHASSIS_ESKF_P0_C` | 1e-2 | `TUNE` | 初始协方差 | 手动 |
| `APP_CHASSIS_ESKF_SLIP_RES_LO_MPS`、`APP_CHASSIS_ESKF_SLIP_RES_HI_MPS`、`APP_CHASSIS_ESKF_SLIP_MIN_SPEED_MPS`、`APP_CHASSIS_ESKF_CONF_FLOOR`、`APP_CHASSIS_ESKF_CONF_TAU_RECOVERY_S` | 0.10 / 0.30 / 0.15 / 0.05 / 0.5 | `TUNE`/`MEAS?` | 打滑置信度阈值/下限/恢复时间；经验阈值，可从残差数据调 | 非严格 RLS；可由实测调参 |
| `APP_CHASSIS_ESKF_ACC_SCALE` | 1.0 | `TUNE`/`CAL?` | 加速度输出尺度；注释“静态 abs(acc) 标定前先 1.0”；`data/1` 实测 abs(acc)约 9.60~9.63 | **待标定**；影响载荷/质量/力 RLS |
| `APP_CHASSIS_ESKF_ACC_LPF_RC_S`、`APP_CHASSIS_ESKF_ACC_GATE_ON_MPS2`、`APP_CHASSIS_ESKF_ACC_GATE_OFF_MPS2` | 0.05 / 0.8 / 0.3 | `TUNE` | 加速度 LPF、重力门控阈值 | 手动 |
| `APP_CHASSIS_VOFA_CH_NUM`、`APP_CHASSIS_VOFA_SEND_DIV` | 67 / 2 | `CFG` | 67 通道（含 CH65~67 CPU）；500Hz/2=250Hz | 遥测配置；非 RLS |
| `APP_CHASSIS_VOFA_FRAME_OBSERVER`、`APP_CHASSIS_VOFA_FRAME_CONTROL`、`APP_CHASSIS_VOFA_FRAME_RLS`、`APP_CHASSIS_VOFA_FRAME_STEER`、`APP_CHASSIS_VOFA_FRAME_SELECT` | 0 / 1 / 2 / 3 / OBSERVER | `CFG` | 同一个 67ch 串口流选择观测器/控制/RLS/舵向调试帧；RLS 帧发 3 个 RLS 的拟合参数/计数/标志，不发预测 | 当前切到 OBSERVER（下一阶段 IMU/观测器）；调 3 PID 切 CONTROL |
| `APP_IMU_VOFA_BASE_CH`、`APP_IMU_VOFA_ENABLE` | 26 / 0 | `CFG` | ESKF 标定块通道/开关；当前关闭 | 遥测配置 |
| `APP_CHASSIS_YAW_DM_CAN_ID`、`APP_CHASSIS_YAW_DM_MASTER_ID`、`APP_CHASSIS_YAW_DM_POS_MAX`、`APP_CHASSIS_YAW_DM_VEL_RANGE`、`APP_CHASSIS_YAW_DM_T_RANGE`、`APP_CHASSIS_YAW_DM_TIMEOUT_MS`、`APP_CHASSIS_YAW_DM_RELOAD_COUNT` | 0x001 / 0x011 / π / 30 / 10 / 1 / 0 | `HW`/`CFG` | DM4310 反馈协议/量程/ID/超时；量程为驱动缩放 | 电机/协议配置；非 RLS |
| `APP_STEER_LPF_RC`、`APP_STEER_CURRENT_LPF_RC`、`APP_STEER_SPEED_MA_ENABLE`、`APP_STEER_DT_MAX_S`、`APP_STEER_STALE_GAP_S`、`APP_STEER_VOFA_ENABLE`、`APP_STEER_ANGLE_I_LIMIT`、`APP_STEER_SPEED_KD`、`APP_STEER_CURRENT_KD` | 0.02 / 0 / 0 / 0.01 / 0.05 / 0 / 0 / 0 / 0 | `TUNE`/`CFG` | 舵向 LPF、电流环原始电流、速度 MA、dt/陈旧门限、VOFA 开关、位置环不加 I、D 项为 0 | 手动/开关 |
| `APP_STEER_TEST_ENABLE`、`APP_STEER_TEST_SQUARE`、`APP_STEER_TEST_AMP_RAD`、`APP_STEER_TEST_FREQ_HZ`、`APP_STEER_TEST_ZERO_WHEEL_TORQUE` | 0 / 1 / DEG_TO_RAD(60) / 0.25 / 1 | `TUNE` | 舵向 PID 调试自动激励开关/波形/幅值/频率/测试时轮向 0 力矩；当前调完关闭 | 当前手动调试；非 RLS；抬轮/地面按需 |
| `APP_CHASSIS_VXY_KD`、`APP_CHASSIS_W_KD`、`APP_CHASSIS_W_PID_DEADBAND`、`APP_CHASSIS_YAW_ANGLE_PID_DEADBAND` | 0 | `TUNE` | 速度/角速度 PID 微分项和死区；当前全 0 | 手动；非 RLS |
| `APP_CHASSIS_COMM_TX_ID`、`APP_CHASSIS_COMM_RX_ID`、`APP_CHASSIS_COMM_CAN_TIMEOUT_MS`、`APP_CHASSIS_COMM_DAEMON_RELOAD_MS`、`APP_CHASSIS_MOTOR_DAEMON_RELOAD_MS`、`APP_CHASSIS_MOTOR_CAN_TIMEOUT_MS` | 0x110 / 0x100 / 1 / 10 / 100 / 1 | `HW`/`CFG` | 云台 comm CAN ID/超时；电机反馈看门狗 | 通信/看门狗配置 |
| `APP_CHASSIS_SUPER_CAP_TX_ID`、`APP_CHASSIS_SUPER_CAP_RX_ID`、`APP_CHASSIS_SUPER_CAP_CAN_TIMEOUT_MS`、`APP_CHASSIS_SUPER_CAP_DAEMON_RELOAD_MS`、`APP_CHASSIS_SUPER_CAP_SEND_PERIOD_MS`、`APP_CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W` | 0x061 / 0x052 / 1 / 100 / 20 / 70 | `HW`/`CFG` | 超容 YQ2027 协议/周期；70W 为裁判/上游功率上限设置（当前只发使能+反馈接入，未做 QP 功率约束） | 超容/规则配置；功率 RLS 需另加测量日志 |
| `APP_STEER_REV_HYST_RAD` | 0.0873 | `TUNE` | ±180° 等价解回切迟滞（5°） | 手动；非 RLS |
| `APP_STEER_ANGLE_KP`、`APP_STEER_ANGLE_KI`、`APP_STEER_ANGLE_KD`、`APP_STEER_ANGLE_D_LPF_RC`、`APP_STEER_SPEED_MAX` | 14 / 0 / 0.40 / 0.02 / 10.0 | `TUNE` | 舵向位置环 PID/限幅；data/5 第一轮 KP 8→12、KD 0.2→0.4；第二轮 KP 12→14、SPEED_MAX 8→10 | 手动；非 RLS |
| `APP_STEER_SPEED_KP`、`APP_STEER_SPEED_KI`、`APP_STEER_SPEED_I_LIMIT`、`APP_STEER_CURRENT_MAX` | 0.6 / 0.20 / 1.0 / 2.5 | `TUNE` | 舵向速度环 PID/输出限幅；data/5 第一轮 KP 0.5→0.6；第二轮 CURRENT_MAX 2→2.5 | 手动；非 RLS |
| `APP_STEER_CURRENT_KP`、`APP_STEER_CURRENT_KI`、`APP_STEER_CURRENT_I_LIMIT`、`APP_STEER_VOLT_MAX` | 6.0 / 200.0 / 16.0 / 18.0 | `TUNE`/`HW` | 舵向电流环（输出实际为 V）/电压限幅；data/5 后 KP 3→6、KI 100→200 | 手动/硬件；非 RLS |
| `APP_STEER_PREDICT_ENABLE`、`APP_STEER_PREDICT_DELAY_S`、`APP_STEER_PREDICT_ACCEL_ENABLE`、`APP_STEER_PREDICT_ACCEL_LPF_TAU_S`、`APP_STEER_PREDICT_ACCEL_GAIN`、`APP_STEER_PREDICT_IN_CONTROL` | 1 / 0.004 / 1 / 0.02 / 1.0 / 1 | `CFG`/`舵向rls`/`ID?` | 舵角预测开关/延迟/加速度模型；注释 DELAY TODO 用新数据拟合；6 项来源已改为 `舵向rls` | DELAY/GAIN 可做系统辨识；J/B/Fc 由 `lib_rls_steer` 在线 RLS |
| `APP_CHASSIS_GRAVITY` | 9.81 | `CONST` | 物理常数 | 非 RLS |
| `APP_CHASSIS_FF_ACC_LPF_RC`、`APP_CHASSIS_FF_ACC_MAX`、`APP_CHASSIS_FF_ALPHA_LPF_RC`、`APP_CHASSIS_FF_ALPHA_MAX`、`APP_CHASSIS_SLOPE_LPF_RC`、`APP_CHASSIS_SLOPE_ACC_GATE` | 0.05 / 8.0 / 0.05 / 20.0 / 1.0 / 1.0 | `TUNE` | 指令加速度/角加速度 LPF/限幅；坡度 LPF/门控 | 手动；非 RLS |
| `APP_CHASSIS_VXY_KP`、`APP_CHASSIS_VXY_KI`、`APP_CHASSIS_VXY_I_LIMIT`、`APP_CHASSIS_VXY_KD` | 1000 / 80 / 1500 / 0 | `TUNE` | vx/vy 速度误差矢量模长的单 PID（输出修正力模长，方向取速度误差方向）；注释说“已从 1000/80 降到 200/10”，但当前宏值仍是 1000/80（注释与值不一致） | 手动/旧车；需确认最终增益；非 RLS |
| `APP_CHASSIS_W_KP`、`APP_CHASSIS_W_KI`、`APP_CHASSIS_W_I_LIMIT` | 20 / 5 / 15 | `TUNE` | yaw 内环 PID；注释说“从 20/5 降到 10/2”，当前宏值仍是 20/5 | 手动/旧车；需确认；非 RLS |
| `APP_CHASSIS_VXY_DEADBAND`、`APP_CHASSIS_VXY_OUT_LPF_RC`、`APP_CHASSIS_W_OUT_LPF_RC` | 0.02 / 0.02 / 0.02 | `TUNE` | 速度/角速度死区与输出 LPF | 手动 |
| `APP_CHASSIS_YAW_ANGLE_KP`、`APP_CHASSIS_YAW_ANGLE_KI`、`APP_CHASSIS_YAW_ANGLE_KD`、`APP_CHASSIS_YAW_ANGLE_I_LIMIT`、`APP_CHASSIS_YAW_ANGLE_OUT_MAX`、`APP_CHASSIS_YAW_ANGLE_DEADZONE` | 2 / 0 / 0 / 3.0 / 5.0 / 2° | `TUNE` | 外环角度 PID；外环 P-only；输出含前馈限幅；死区 | 手动；非 RLS |
| `APP_CHASSIS_GYRO_W` | 6.0 | `TUNE` | 小陀螺固定角速度；注释写“4 rad/s 约 0.64 r/s”，当前宏值 6.0（注释与值不一致） | 手动；需确认；非 RLS |
| `APP_CHASSIS_W_TEST_ENABLE`、`APP_CHASSIS_W_TEST_AMP_RADPS`、`APP_CHASSIS_W_TEST_FREQ_HZ` | 0 / 3.0 / 0.1 | `TUNE` | 整车变速旋转自动激励：`w_cmd=A·sin(2πft)`，vx/vy 强制 0，绕过 yaw 外环；位置范围 A/(πf)=9.55 rad≈1.52 圈（默认） | 用于 Jz 辨识；非 RLS；安全场地 |
| `APP_CHASSIS_FVXY_MAX`、`APP_CHASSIS_MZ_MAX` | 502 / 109 | `CONST`/`HW`（派生） | 水平合力模长与 Mz 输出限幅；按 Kt/gear/R 推导的全车电机上限 | 与 `APP_WHEEL_TORQUE_CONSTANT`/轮径/减速比/电流上限联动；非 RLS |
| `APP_CHASSIS_YAW_FB_TIMEOUT_US` | 100000 | `TUNE`/`CFG` | DM4310 yaw 反馈新鲜度窗口 | 安全配置 |
| `CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM`、`CHASSIS_ALLOCATOR_COMPUTE_QP`、`CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM`、`CHASSIS_ALLOCATOR_OUTPUT_QP`、`CHASSIS_ALLOCATOR_OUTPUT_SELECT` | 1 / 1 / 0 / 1 / MIN_NORM | `CFG` | 两路都算、当前送电机最小范数、QP 只上 VOFA；QP 输出分支仍 #error | 测试配置；非 RLS |
| `APP_CHASSIS_QP_MU` | 0.7 | `TUNE`/`RLS?` | QP 摩擦圆 μ；当前 4 轮共用；代码/注释未给来源 | 需确认手动假设还是 RLS；见 §2.2 |
| `APP_CHASSIS_QP_WHEEL_FORCE_MAX_N` | 125.5 | `CONST`/`HW`（派生） | 由 M3508 20A × Kt 0.02 × gear / R=0.05025 得到；单轮驱动上限 | 与轮径/Kt/gear/电流上限联动，非独立参数 |
| `APP_CHASSIS_QP_LOAD_TRANSFER` | 1 | `CFG` | 是否用 ESKF 加速度做载荷转移；当前打开；依赖 `CHASSIS_CG_HEIGHT`、质量 | 开关；质量已确认 SW；CG/称重待确认 |

---

## 5. 建议的下一步（RLS 架构）

1. **先定尺度和标定**：轮径/减速比/陀螺 z 尺度、加速度计尺度、Kt、温度漂移。否则后续 Fc/B/J/功率参数的回归量都有系统偏差。
2. **先定“广义摩擦”还是“逐轮滚动阻力”**：
   - 车体广义 `Fx/Fy/Mz`：直接对应现有 `APP_CHASSIS_FRIC_*`，但需要实测 W/加速度；
   - 逐轮 `Fc/B/bias`：材料/测点和门控更符合旧半舵 RLS 文档，但需要新增逐轮参数/前馈映射；
   - 两者不建议同时作为控制前馈，否则会重复补偿。
3. **补齐观测日志**：逐轮电机 `current/torque/speed/temperature`、舵向 `current/speed`、超容 `chassis_power_w/referee_power_w/chassis_power_limit_w/cap_energy_percent`、IMU 温度、称重 4 轮静载（当前为标称质量推算）；当前 CONTROL 帧只含请求/分配 W 和模型 N，不够做实测 RLS。
4. **称重驱动**：`fn_static` 当前是 4 轮标称质量 × g（有效但非实测）；做质量/CG/载荷转移/μ RLS 前仍建议接入 4 路称重，或者明确用 SW/整车厂数据。
5. **功率 RLS**：功率模型 `k1/k2` 由 RLS 拟合，`k3` 由 app 自动静态标定，不再需要新增 robot/app 宏；执行参数和标定阈值在 `app_rls_parameter.h`。超容功率只测 4 轮向；记录超容功率与 4 轮 τ/ω（舵向不进功率模型）；功率模型是经验模型，需和 Kt 标定分开做。
6. **RLS 采样与门控**：参考 `other/rls_底盘接入分析.md` 的方法（低速/加速度门控、双向多速度段、同一低通、用实测扭矩而非 PID 输出、明确遗忘因子/参数区间/失败冻结）。该文档是半舵版，当前全舵要按 4 轮/称重/超容重新适配。

## 6. 证据与参考

- 参数文件：[robot_def.h](../robot_def.h)、[app_parameter.h](../app_parameter.h)、[app_rls_parameter.h](../app_rls_parameter.h)
- 底盘陀螺零偏：[chassis_calibration_2026-12-14.md](../../../../data/1/analysis/chassis_calibration_2026-12-14.md)
- 底盘 IMU 杆臂/轮速-陀螺 7% 尺度：[lever_arm_2026-12-14.md](../../../../data/1/analysis/lever_arm_2026-12-14.md)
- 轮速/陀螺尺度仿真记录：[chassis_eskf_2026-12-15/README.md](../../../../data/1/analysis/chassis_eskf_2026-12-15/README.md)
- 历史机械尺寸/轮径/质量注释（旧备份，仅线索）：[robot_def.h.before_revert](../../../../data/1/analysis/chassis_revert_2026-12-15/robot_def.h.before_revert)
- RLS 方法（半舵版，方法可参考）：[rls_底盘接入分析.md](../../../../other/rls_底盘接入分析.md)
- QP 软跟踪/功率行选型：[力分配QP求解器选型.md](../../../../other/力分配QP求解器选型.md)
- 当前驱动电机反馈结构：[drv_djimotor_broadcast.h](../../../drv/drv_motor/drv_djimotor_broadcast/drv_djimotor_broadcast.h)
- 超容反馈结构：[drv_super_cap_yq2027.h](../../../drv/drv_super_cap_yq2027/drv_super_cap_yq2027.h)
- 当前控制帧/称重占位：[app_chassis.c](../app_chassis/app_chassis.c)

## 7. 来源确认结果与剩余问题（汇总）

已确认 SW：`CHASSIS_HALF_LEN`、`CHASSIS_HALF_WIDTH`、`CHASSIS_WHEEL_RADIUS`、`APP_WHEEL_GEAR_RATIO`、`APP_STEER_GEAR_RATIO`、`CHASSIS_IMU_*_AXIS`、`APP_CHASSIS_MASS_*`。

仍待确认/处理：

1. `CHASSIS_HALF_LEN/WIDTH`：SW 已确认；当前 0.1535；历史机械值 0.15351，是否要按更高精度更新。
2. `CHASSIS_WHEEL_RADIUS`：SW 已确认；当前 0.05025；历史备份 105mm/0.0525 和 0.053846 是旧记录；轮速/陀螺尺度仍需用标定确认（data/6 约 9%）。
3. `CHASSIS_CG_HEIGHT`：已标 `辨识`；当前无称重，不能可靠辨识；需机械实测/称重或加称重传感器；仍暂按 0.10。
4. `CHASSIS_IMU_POS_Z`：非 SW；X/Y 是杆臂拟合；Z 是否机械实测？
5. `APP_WHEEL_TORQUE_CONSTANT`：非 SW；当前手册值 0.02；是否准备做功率 RLS？
6. `APP_CHASSIS_QP_MU`：0.7 是手动假设还是后续 RLS 辨识？
7. 下一步 RLS 做“车体广义摩擦”还是“逐轮滚动阻力”，或者两者分开做？
8. 功率 RLS 是否要纳入超容 `chassis_power_w`/`referee_power_w` 和功率模型 `k1/k2/k3`？
9. 称重驱动是否近期接入？它是 CG/质量/载荷转移/μ RLS 的前置条件。

## 8. RLS 专用参数头（app_rls_parameter.h）

> 功率 RLS 的归一化尺度等于最后收敛的 Kt/k1/k2，初始 θ 均为 1.0；`APP_RLS_POWER_PARAM_MIN/MAX=0.8/1.2` 把三个参数限制在各自最终值的 ±20%。

`app_rls_parameter.h` 放 RLS 调度、更新/预测开关、功率静态标定阈值、归一化尺度、功率启动值和参数限幅；不放入 `robot_def.h` / `app_parameter.h`，避免两个主参数头继续膨胀。

| 宏 | 当前值 | 来源 | 用途 |
|---|---:|---|---|
| `APP_RLS_UPDATE_PERIOD_S` | `0.02f` | `调参` | 500Hz 控制任务中每 20ms 更新一次 |
| `APP_RLS_POWER_UPDATE_ENABLE` | `1u` | `调参` | 功率 RLS 更新使能 |
| `APP_RLS_CHASSIS_UPDATE_ENABLE` | `0u` | `调参` | 当前暂搁置整车 RLS |
| `APP_RLS_STEER_UPDATE_ENABLE` | `0u` | `调参` | 当前暂搁置舵向 RLS |
| `APP_RLS_POWER_PREDICT_ENABLE` | `1u` | `调参` | 功率 RLS 预测输出使能 |
| `APP_RLS_POWER_STATIC_CAL_ENABLE` | `1u` | `调参` | 静止静态功率自动标定使能 |
| `APP_RLS_POWER_STATIC_CAL_CURRENT_MAX_A` | `0.3f` | `调参` | 静态标定电流上限 |
| `APP_RLS_POWER_STATIC_CAL_SPEED_MAX_RADPS` | `0.5f` | `调参` | 静态标定速度上限 |
| `APP_RLS_POWER_STATIC_CAL_SAMPLES` | `50u` | `调参` | 连续 1 s 标定样本数 |
| `APP_RLS_POWER_STATIC_K3_MIN_W` | `0.0f` | `调参` | 静态功率平均值下限 |
| `APP_RLS_POWER_KT_SCALE_NM_PER_A` | `0.02f` | `调参` | 功率 Kt 归一化尺度 |
| `APP_RLS_POWER_K1_SCALE_W_PER_RADPS` | `0.01f` | `调参` | 功率 k1 归一化尺度 |
| `APP_RLS_POWER_K2_SCALE_W_PER_A2` | `0.1f` | `调参` | 功率 k2 归一化尺度 |
| `APP_RLS_CHASSIS_MASS_SCALE_KG` | `10.0f` | `调参` | 整车质量归一化尺度 |
| `APP_RLS_CHASSIS_FC_SCALE_N` | `10.0f` | `调参` | 整车 Fc 归一化尺度 |
| `APP_RLS_CHASSIS_B_SCALE_NS_PER_M` | `1.0f` | `调参` | 整车 B 归一化尺度 |
| `APP_RLS_CHASSIS_J_SCALE_KGM2` | `1.0f` | `调参` | 整车 Jz 归一化尺度 |
| `APP_RLS_CHASSIS_FC_Z_SCALE_NM` | `1.0f` | `调参` | 整车 Fc_z 归一化尺度 |
| `APP_RLS_CHASSIS_B_Z_SCALE_NMS_PER_RAD` | `0.1f` | `调参` | 整车 B_z 归一化尺度 |
| `APP_RLS_STEER_J_SCALE_KGM2` | `0.01f` | `调参` | 舵向 J 归一化尺度 |
| `APP_RLS_STEER_B_SCALE_NMS_PER_RAD` | `0.1f` | `调参` | 舵向 B 归一化尺度 |
| `APP_RLS_STEER_FC_SCALE_NM` | `0.1f` | `调参` | 舵向 Fc 归一化尺度 |
| `APP_RLS_POWER_KT_INIT_NM_PER_A` | `0.018212f` | `调参` | 功率 Kt 启动/限幅基准 |
| `APP_RLS_POWER_K1_INIT_W_PER_RADPS` | `0.009214f` | `调参` | 功率 k1 启动/限幅基准 |
| `APP_RLS_POWER_K2_INIT_W_PER_A2` | `0.134873f` | `调参` | 功率 k2 启动/限幅基准 |
| `APP_RLS_POWER_K3_INIT_W` | `4.237813f` | `调参` | 静态 k3 初值 |
| `APP_RLS_POWER_PARAM_MIN` | `0.8f` | `调参` | 功率 RLS 归一化下限 |
| `APP_RLS_POWER_PARAM_MAX` | `1.2f` | `调参` | 功率 RLS 归一化上限 |
