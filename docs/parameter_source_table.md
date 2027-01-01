# 参数来源填写表（robot_def.h + app_parameter.h + app_rls_parameter.h）

> 范围：三个主头文件和 [wheel_id_parameter.h](../lib/wheel_id_parameter.h) 中的参数（不含 include guard），按源文件序号排列，共 331 项。

> 主表保留 50 项；单独标题：`调参` 170、`优化算法设置` 3、`SW` 17、`标定零点` 14、`测量` 4、`常量计算量` 19、`不重要` 54。

> 序号沿用原表，各分区内按原序号排序；主表序号不连续是因为其他来源已移到对应标题。RLS 帧宏编号 221，RLS 专用参数头编号 222~249（整车 RLS 相关 224、235~240 已删除）；舵向调试帧/激励宏编号 250~255；256~258 已删除；电机能力/派生限幅宏编号 259~267；限幅余量系数编号 268；整车逐频辨识开关编号 273。功率增量与预留量编号 278、279。四轮架空辨识与保护参数编号 280、285、286、288、295～300、302、303。289～294 为 LF 轮端模型，306 为 SOCP 前馈功率占比上限，307～324 为 LB、RB、RF 轮端模型。325～335 为顶墙动摩擦辨识参数。336～343 为各轮正反向高速黏性系数，344 为共用分段速度。345～356、360～363 为低负载空转观测及控制参数。364～368 为功率 RLS 估计参数。

> 已把 6 个 `APP_STEER_PREDICT_*` 的来源改为 `舵向rls`（其中 3 项原先在 `优化算法设置`）；当前 `舵向rls` 未单开标题，仍在主表。

> 当前 `APP_CHASSIS_VOFA_FRAME_SELECT` 设为 `SOCP_CHECK`（125 Hz 闭环验证），单任务 500Hz（指令、力控、舵向、观测和 SOCP 每拍更新）。RLS 帧只发拟合参数/静态标定/功率预测。
>
> 新增控制任务调度/分频参数 `APP_CHASSIS_TASK_FREQ_MS`、`APP_CHASSIS_FORCE_DIV`、`APP_CHASSIS_FORCE_DIV_INIT`（序号 270~272）；类型见下表“控制任务调度/分频参数（类型）”。

> 维护约定：以后每新增、删除或改名一个宏，必须同步更新本表（以及 `parameter_source_table.csv`）；新增宏默认进主表，来源及分区以“来源种类”表的“已单独开标题”标记为准。
>
> 调参/辨识的处理顺序、激励工况和对应脚本见 [tuning_guide.md](tuning_guide.md)。

> `app_rls_parameter.h` 专门放 RLS 调度、更新/预测开关、静态标定阈值、归一化尺度和功率启动/限幅基准；避免继续膨胀 robot_def.h / app_parameter.h。


## 控制任务调度/分频参数（类型）

> 宏本身是无类型整型常量；下表的“类型”是代码中实际使用该宏的变量/接口类型，新增或改值时按此约束。`app_parameter.h` 已加入编译期范围检查。

| 宏 | 当前值 | 类型 | 说明 |
|---|---|---|---|
| `APP_CHASSIS_TASK_FREQ_MS` | `2u` | `uint32_t` | 单任务周期 (ms)，500Hz；`APP_TASK_DEF` 的周期入参 |
| `APP_CHASSIS_FORCE_DIV` | `1u` | `uint8_t` | 指令、力控和超电反馈每个底盘周期更新 |
| `APP_CHASSIS_FORCE_DIV_INIT` | `0u` | `uint8_t` | 首拍执行，必须小于 `APP_CHASSIS_FORCE_DIV` |
| `APP_CHASSIS_VOFA_SEND_DIV` | `4u` | `uint8_t` | VOFA 分频值/计数器，SOCP_CHECK 125Hz（允许 1~255） |
| `APP_CHASSIS_MS_TO_S` | `0.001f` | `float` | 任务 dt (ms) → 控制 dt (s) |

## 来源种类（按当前表格统计）

| 来源 | 数量 | 已单独开标题 | 所在位置 |
|---|---:|---:|---|
| `调参` | 170 | 是 | ## 调参 |
| `不重要` | 54 | 是 | ## 不重要 |
| `SW` | 17 | 是 | ## SW |
| `标定零点` | 14 | 是 | ## 标定零点 |
| `常量计算量` | 13 | 是 | ## 常量计算量 |
| `辨识` | 36 | 否 | 主表 |
| `rls` | 2 | 否 | 主表 |
| `舵向rls` | 6 | 否 | 主表 |
| `测量` | 4 | 是 | ## 测量 |
| `优化算法设置` | 3 | 是 | ## 优化算法设置 |
| `官方手册` | 6 | 否 | 主表 |
| `参数计算量` | 6 | 否 | ## 常量计算量 |

> 说明：`辨识`、`rls`、`官方手册`、`舵向rls` 仍在主表；其中 `rls` 2 项对应惯量/新分配器 μ；整车 RLS 已删除。`参数计算量` 放在 `常量计算量` 区。

## 参数主表

| # | 文件 | 参数 | 当前值 | 代码注释/备注 | 来源 |
|---:|---|---|---|---|---|
| 4 | robot_def.h | `CHASSIS_CG_HEIGHT` | `0.20f` | TODO 实测质心高度 | 辨识 |
| 35 | robot_def.h | `CHASSIS_IMU_GYRO_BIAS_X` | `(-0.000864f)` |  | 辨识 |
| 36 | robot_def.h | `CHASSIS_IMU_GYRO_BIAS_Y` | `(+0.005120f)` |  | 辨识 |
| 37 | robot_def.h | `CHASSIS_IMU_GYRO_BIAS_Z` | `(-0.001384f)` |  | 辨识 |
| 38 | robot_def.h | `CHASSIS_IMU_GYRO_BIAS_TEMPCO_X` | `(0.0f)` |  | 辨识 |
| 39 | robot_def.h | `CHASSIS_IMU_GYRO_BIAS_TEMPCO_Y` | `(0.0f)` |  | 辨识 |
| 40 | robot_def.h | `CHASSIS_IMU_GYRO_BIAS_TEMPCO_Z` | `(0.0f)` |  | 辨识 |
| 41 | robot_def.h | `CHASSIS_IMU_TEMP_REF_C` | `(15.13f)` |  | 辨识 |
| 59 | robot_def.h | `APP_WHEEL_TORQUE_CONSTANT` | `0.02f` |  | 官方手册 |
| 60 | robot_def.h | `APP_STEER_TORQUE_CONSTANT` | `0.741f` |  | 官方手册 |
| 68 | robot_def.h | `APP_CHASSIS_YAW_INERTIA` | `0.93f` | 惯量前馈 (kg·m²) | rls |
| 177 | app_parameter.h | `APP_STEER_PREDICT_ENABLE` | `1u` |  | 舵向rls |
| 178 | app_parameter.h | `APP_STEER_PREDICT_DELAY_S` | `0.004f` | TODO: 用新数据拟合；先按 2 个控制周期估 | 舵向rls |
| 179 | app_parameter.h | `APP_STEER_PREDICT_ACCEL_ENABLE` | `1u` |  | 舵向rls |
| 180 | app_parameter.h | `APP_STEER_PREDICT_ACCEL_LPF_TAU_S` | `0.02f` |  | 舵向rls |
| 181 | app_parameter.h | `APP_STEER_PREDICT_ACCEL_GAIN` | `1.0f` |  | 舵向rls |
| 182 | app_parameter.h | `APP_STEER_PREDICT_IN_CONTROL` | `1u` |  | 舵向rls |
| 218 | app_parameter.h | `APP_CHASSIS_ALLOC_MU` | `1.5f` |  | rls |
| 259 | robot_def.h | `M3508_MAX_CURRENT_A` | `20.0f` | C620/M3508 电流量程 | 官方手册 |
| 260 | robot_def.h | `M3508_NO_LOAD_SPEED_RPM` | `9400.0f` | M3508 空载转速 | 官方手册 |
| 261 | robot_def.h | `M3508_RATED_SPEED_RPM` | `9085.0f` | M3508 额定转速 | 官方手册 |
| 262 | robot_def.h | `GM6020_NO_LOAD_SPEED_RPM` | `320.0f` | GM6020 空载转速 | 官方手册 |
| 289 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LF].inertia` | `0.00415f` | 轮端等效惯量 (kg·m²) | 辨识 |
| 290 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LF].friction_coulomb_pos` | `0.144608369f` | 正向库仑摩擦 (N·m) | 辨识 |
| 291 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LF].friction_coulomb_neg` | `0.138807127f` | 反向库仑摩擦 (N·m) | 辨识 |
| 292 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LF].friction_viscous_low_pos` | `0.00720346744f` | 正向低速黏性系数 B1 (N·m·s/rad) | 辨识 |
| 293 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LF].friction_viscous_low_neg` | `0.00776754867f` | 反向低速黏性系数 B1 (N·m·s/rad) | 辨识 |
| 307 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LB].inertia` | `0.00424f` | 轮端等效惯量 (kg·m²) | 辨识 |
| 308 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LB].friction_coulomb_pos` | `0.0857960604f` | 正向库仑摩擦 (N·m) | 辨识 |
| 309 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LB].friction_coulomb_neg` | `0.0828895844f` | 反向库仑摩擦 (N·m) | 辨识 |
| 310 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LB].friction_viscous_low_pos` | `0.00358660098f` | 正向低速黏性系数 B1 (N·m·s/rad) | 辨识 |
| 311 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LB].friction_viscous_low_neg` | `0.00332454405f` | 反向低速黏性系数 B1 (N·m·s/rad) | 辨识 |
| 313 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RB].inertia` | `0.00405f` | 轮端等效惯量 (kg·m²) | 辨识 |
| 314 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RB].friction_coulomb_pos` | `0.113102232f` | 正向库仑摩擦 (N·m) | 辨识 |
| 315 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RB].friction_coulomb_neg` | `0.12313727f` | 反向库仑摩擦 (N·m) | 辨识 |
| 316 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RB].friction_viscous_low_pos` | `0.00922450418f` | 正向低速黏性系数 B1 (N·m·s/rad) | 辨识 |
| 317 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RB].friction_viscous_low_neg` | `0.00688421579f` | 反向低速黏性系数 B1 (N·m·s/rad) | 辨识 |
| 319 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RF].inertia` | `0.00407f` | 轮端等效惯量 (kg·m²) | 辨识 |
| 320 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RF].friction_coulomb_pos` | `0.082470924f` | 正向库仑摩擦 (N·m) | 辨识 |
| 321 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RF].friction_coulomb_neg` | `0.0876927937f` | 反向库仑摩擦 (N·m) | 辨识 |
| 322 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RF].friction_viscous_low_pos` | `0.0072781775f` | 正向低速黏性系数 B1 (N·m·s/rad) | 辨识 |
| 323 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RF].friction_viscous_low_neg` | `0.00577715653f` | 反向低速黏性系数 B1 (N·m·s/rad) | 辨识 |
| 336 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LF].friction_viscous_high_pos` | `0.00535117387f` | 正向高速黏性系数 B2 (N·m·s/rad) | 辨识 |
| 337 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LF].friction_viscous_high_neg` | `0.0046379585f` | 反向高速黏性系数 B2 (N·m·s/rad) | 辨识 |
| 338 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LB].friction_viscous_high_pos` | `0.00162895162f` | 正向高速黏性系数 B2 (N·m·s/rad) | 辨识 |
| 339 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LB].friction_viscous_high_neg` | `0.00117898063f` | 反向高速黏性系数 B2 (N·m·s/rad) | 辨识 |
| 340 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RB].friction_viscous_high_pos` | `0.00279497994f` | 正向高速黏性系数 B2 (N·m·s/rad) | 辨识 |
| 341 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RB].friction_viscous_high_neg` | `0.00268590621f` | 反向高速黏性系数 B2 (N·m·s/rad) | 辨识 |
| 342 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RF].friction_viscous_high_pos` | `0.00258046211f` | 正向高速黏性系数 B2 (N·m·s/rad) | 辨识 |
| 343 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RF].friction_viscous_high_neg` | `0.00279294626f` | 反向高速黏性系数 B2 (N·m·s/rad) | 辨识 |

## 调参

| # | 文件 | 参数 | 当前值 | 代码注释/备注 | 来源 |
|---:|---|---|---|---|---|
| 78 | app_parameter.h | `APP_IMU_ACC_RANGE` | `BMI088_ACC_RANGE_3G` |  | 调参 |
| 79 | app_parameter.h | `APP_IMU_ACC_BWP` | `BMI088_ACC_BWP_NORMAL` |  | 调参 |
| 80 | app_parameter.h | `APP_IMU_ACC_ODR` | `BMI088_ACC_ODR_400` |  | 调参 |
| 81 | app_parameter.h | `APP_IMU_GYRO_RANGE` | `BMI088_GYRO_RANGE_2000` |  | 调参 |
| 82 | app_parameter.h | `APP_IMU_GYRO_CONF` | `BMI088_GYRO_CONF_1000_116` |  | 调参 |
| 83 | app_parameter.h | `APP_IMU_WORK_MODE` | `BMI088_MODE_INT` |  | 调参 |
| 84 | app_parameter.h | `APP_IMU_SPI_MODE` | `BSP_DMA_MODE` |  | 调参 |
| 86 | app_parameter.h | `APP_IMU_Q_ATT` | `1e-5f` |  | 调参 |
| 87 | app_parameter.h | `APP_IMU_Q_BG` | `0.0f` |  | 调参 |
| 88 | app_parameter.h | `APP_IMU_R_ACC` | `4e-2f` |  | 调参 |
| 89 | app_parameter.h | `APP_IMU_P0_ATT` | `0.0f` | 0 = 模块默认 1e-2 | 调参 |
| 90 | app_parameter.h | `APP_IMU_P0_BG` | `0.0f` | 0 = 模块默认 1e-4 | 调参 |
| 91 | app_parameter.h | `APP_IMU_BIAS_EST_DISABLE` | `1u` | 1 = 冻结零偏残差（用离线标定值，不估 b_g）；0 = 在线估零偏 | 调参 |
| 92 | app_parameter.h | `APP_IMU_DT_MAX_S` | `0.01f` |  | 调参 |
| 93 | app_parameter.h | `APP_IMU_TEMP_LPF_ALPHA` | `0.01f` |  | 调参 |
| 94 | app_parameter.h | `APP_IMU_GYRO_GATE` | `1.5f` | 小陀螺模式 3 rad/s 时 acc 会被门掉；靠陀螺维持姿态，停转后恢复 | 调参 |
| 101 | app_parameter.h | `APP_CHASSIS_ESKF_Q_ATT` | `1.0e-5f` | rad²/s | 调参 |
| 102 | app_parameter.h | `APP_CHASSIS_ESKF_Q_V` | `2.5e-3f` | (m/s)²/s | 调参 |
| 103 | app_parameter.h | `APP_CHASSIS_ESKF_Q_W` | `1.0e-3f` | (rad/s)²/s | 调参 |
| 104 | app_parameter.h | `APP_CHASSIS_ESKF_Q_C` | `2.0e-3f` | 1/s | 调参 |
| 105 | app_parameter.h | `APP_CHASSIS_ESKF_R_ACC` | `4.0e-2f` | rad² | 调参 |
| 106 | app_parameter.h | `APP_CHASSIS_ESKF_R_WHEEL_DRIVE` | `1.0e-2f` | (m/s)²（实际 /max(c,floor)） | 调参 |
| 107 | app_parameter.h | `APP_CHASSIS_ESKF_R_WHEEL_LATERAL` | `6.4e-3f` | m² | 调参 |
| 108 | app_parameter.h | `APP_CHASSIS_ESKF_R_GYRO_W` | `4.0e-5f` | (rad/s)² | 调参 |
| 109 | app_parameter.h | `APP_CHASSIS_ESKF_R_CONF` | `1.0e-4f` | 1 | 调参 |
| 110 | app_parameter.h | `APP_CHASSIS_ESKF_P0_ATT` | `1.0e-2f` | rad² | 调参 |
| 111 | app_parameter.h | `APP_CHASSIS_ESKF_P0_V` | `1.0e-2f` | (m/s)² | 调参 |
| 112 | app_parameter.h | `APP_CHASSIS_ESKF_P0_W` | `1.0e-2f` | (rad/s)² | 调参 |
| 113 | app_parameter.h | `APP_CHASSIS_ESKF_P0_C` | `1.0e-2f` | 1 | 调参 |
| 114 | app_parameter.h | `APP_CHASSIS_ESKF_SLIP_RES_LO_MPS` | `0.10f` |  | 调参 |
| 115 | app_parameter.h | `APP_CHASSIS_ESKF_SLIP_RES_HI_MPS` | `0.30f` |  | 调参 |
| 116 | app_parameter.h | `APP_CHASSIS_ESKF_SLIP_MIN_SPEED_MPS` | `0.15f` |  | 调参 |
| 117 | app_parameter.h | `APP_CHASSIS_ESKF_CONF_FLOOR` | `0.01f` |  | 调参 |
| 118 | app_parameter.h | `APP_CHASSIS_ESKF_CONF_TAU_RECOVERY_S` | `1.0f` |  | 调参 |
| 119 | app_parameter.h | `APP_CHASSIS_ESKF_ACC_SCALE` | `1.0f` |  | 调参 |
| 120 | app_parameter.h | `APP_CHASSIS_ESKF_ACC_LPF_RC_S` | `0.05f` |  | 调参 |
| 121 | app_parameter.h | `APP_CHASSIS_ESKF_ACC_GATE_ON_MPS2` | `0.8f` |  | 调参 |
| 122 | app_parameter.h | `APP_CHASSIS_ESKF_ACC_GATE_OFF_MPS2` | `0.3f` |  | 调参 |
| 137 | app_parameter.h | `APP_STEER_LPF_RC` | `0.02f` |  | 调参 |
| 138 | app_parameter.h | `APP_STEER_CURRENT_LPF_RC` | `0.0f` | 电流环用原始电流 | 调参 |
| 139 | app_parameter.h | `APP_STEER_SPEED_MA_ENABLE` | `0u` |  | 调参 |
| 141 | app_parameter.h | `APP_STEER_STALE_GAP_S` | `0.05f` |  | 调参 |
| 143 | app_parameter.h | `APP_STEER_ANGLE_I_LIMIT` | `0.0f` | 位置环不加积分 | 调参 |
| 144 | app_parameter.h | `APP_STEER_SPEED_KD` | `0.0f` |  | 调参 |
| 145 | app_parameter.h | `APP_STEER_CURRENT_KD` | `0.0f` |  | 调参 |
| 146 | app_parameter.h | `APP_CHASSIS_VXY_KD` | `0.0f` | 速度误差模长 PID 的微分项 | 调参 |
| 148 | app_parameter.h | `APP_CHASSIS_W_KD` | `0.0f` |  | 调参 |
| 149 | app_parameter.h | `APP_CHASSIS_W_PID_DEADBAND` | `0.0f` |  | 调参 |
| 150 | app_parameter.h | `APP_CHASSIS_YAW_ANGLE_PID_DEADBAND` | `0.0f` |  | 调参 |
| 163 | app_parameter.h | `APP_STEER_REV_HYST_RAD` | `0.0873f` | ±180° 等价解回切迟滞 (5°) | 调参 |
| 164 | app_parameter.h | `APP_STEER_ANGLE_KP` | `14.0f` | data/5 第一轮 8→12、第二轮 12→14 | 调参 |
| 165 | app_parameter.h | `APP_STEER_ANGLE_KI` | `0.0f` |  | 调参 |
| 166 | app_parameter.h | `APP_STEER_ANGLE_KD` | `0.40f` | data/5 地面阶跃后 0.2→0.4 | 调参 |
| 167 | app_parameter.h | `APP_STEER_ANGLE_D_LPF_RC` | `0.02f` |  | 调参 |
| 168 | app_parameter.h | `APP_STEER_SPEED_MAX` | `10.0f` | 角环输出限幅 (rad/s)；data/5 第二轮 8→10 | 调参 |
| 169 | app_parameter.h | `APP_STEER_SPEED_KP` | `0.6f` | data/5 地面阶跃后 0.5→0.6 | 调参 |
| 170 | app_parameter.h | `APP_STEER_SPEED_KI` | `0.20f` |  | 调参 |
| 171 | app_parameter.h | `APP_STEER_SPEED_I_LIMIT` | `1.0f` |  | 调参 |
| 172 | app_parameter.h | `APP_STEER_CURRENT_MAX` | `2.5f` | 速环输出限幅 (A)；data/5 第二轮 2→2.5 | 调参 |
| 173 | app_parameter.h | `APP_STEER_CURRENT_KP` | `6.0f` | V/A；data/5 后 3→6 | 调参 |
| 174 | app_parameter.h | `APP_STEER_CURRENT_KI` | `200.0f` | V/(A·s)；data/5 后 100→200 | 调参 |
| 175 | app_parameter.h | `APP_STEER_CURRENT_I_LIMIT` | `16.0f` | V | 调参 |
| 176 | app_parameter.h | `APP_STEER_VOLT_MAX` | `18.0f` | 电流环输出电压限幅 (V) | 调参 |
| 184 | app_parameter.h | `APP_CHASSIS_FF_ACC_LPF_RC` | `0.05f` | s | 调参 |
| 185 | app_parameter.h | `APP_CHASSIS_FF_ACC_MAX` | `8.0f` | m/s² | 调参 |
| 186 | app_parameter.h | `APP_CHASSIS_FF_ALPHA_LPF_RC` | `0.05f` | s | 调参 |
| 187 | app_parameter.h | `APP_CHASSIS_FF_ALPHA_MAX` | `20.0f` | rad/s² | 调参 |
| 188 | app_parameter.h | `APP_CHASSIS_SLOPE_LPF_RC` | `1.0f` | s | 调参 |
| 189 | app_parameter.h | `APP_CHASSIS_SLOPE_ACC_GATE` | `1.0f` | m/s²，超过此加速度时冻结坡度更新 | 调参 |
| 190 | app_parameter.h | `APP_CHASSIS_VXY_KP` | `1000.0f` | N/(m/s)，速度误差矢量模长 PID | 调参 |
| 191 | app_parameter.h | `APP_CHASSIS_VXY_KI` | `80.0f` | N/(m/s)/s | 调参 |
| 192 | app_parameter.h | `APP_CHASSIS_VXY_I_LIMIT` | `1500.0f` |  | 调参 |
| 196 | app_parameter.h | `APP_CHASSIS_W_KP` | `20.0f` | N·m/(rad/s) | 调参 |
| 197 | app_parameter.h | `APP_CHASSIS_W_KI` | `5.0f` | N·m/(rad/s)/s | 调参 |
| 198 | app_parameter.h | `APP_CHASSIS_W_I_LIMIT` | `15.0f` | N·m | 调参 |
| 199 | app_parameter.h | `APP_CHASSIS_VXY_DEADBAND` | `0.02f` | m/s | 调参 |
| 200 | app_parameter.h | `APP_CHASSIS_VXY_OUT_LPF_RC` | `0.02f` | s | 调参 |
| 201 | app_parameter.h | `APP_CHASSIS_W_OUT_LPF_RC` | `0.02f` | s | 调参 |
| 202 | app_parameter.h | `APP_CHASSIS_YAW_ANGLE_KP` | `2.0f` | (rad/s)/rad | 调参 |
| 203 | app_parameter.h | `APP_CHASSIS_YAW_ANGLE_KI` | `0.0f` | 内环有积分，外环先 P | 调参 |
| 204 | app_parameter.h | `APP_CHASSIS_YAW_ANGLE_KD` | `0.0f` |  | 调参 |
| 205 | app_parameter.h | `APP_CHASSIS_YAW_ANGLE_I_LIMIT` | `3.0f` | rad/s | 调参 |
| 206 | app_parameter.h | `APP_CHASSIS_YAW_ANGLE_OUT_MAX` | `5.0f` | rad/s，外环输出（含前馈）限幅 | 调参 |
| 207 | app_parameter.h | `APP_CHASSIS_YAW_ANGLE_DEADZONE` | `0.034906585f` | 2° | 调参 |
| 208 | app_parameter.h | `APP_CHASSIS_GYRO_W` | `10.0f` | 当前小陀螺指令；运行时按物理上限和 v 动态限幅 | 调参 |
| 209 | app_parameter.h | `APP_CHASSIS_FVXY_MAX` | `502.0f` | N，水平合力模长上限 | 调参 |
| 211 | app_parameter.h | `APP_CHASSIS_MZ_MAX` | `109.0f` | N·m | 调参 |
| 222 | app_rls_parameter.h | `APP_RLS_UPDATE_PERIOD_S` | `0.02f` | 20 ms 更新周期 | 调参 |
| 223 | app_rls_parameter.h | `APP_RLS_POWER_UPDATE_ENABLE` | `1u` | 功率 RLS 更新使能 | 调参 |
| 225 | app_rls_parameter.h | `APP_RLS_STEER_UPDATE_ENABLE` | `0u` | 舵向 RLS 暂搁置 | 调参 |
| 226 | app_rls_parameter.h | `APP_RLS_POWER_PREDICT_ENABLE` | `1u` | 功率预测输出使能 | 调参 |
| 227 | app_rls_parameter.h | `APP_RLS_POWER_STATIC_CAL_ENABLE` | `1u` | 静态功率自动标定使能 | 调参 |
| 228 | app_rls_parameter.h | `APP_RLS_POWER_STATIC_CAL_CURRENT_MAX_A` | `0.3f` | 静态标定电流上限 | 调参 |
| 229 | app_rls_parameter.h | `APP_RLS_POWER_STATIC_CAL_SPEED_MAX_RADPS` | `0.5f` | 静态标定速度上限 | 调参 |
| 230 | app_rls_parameter.h | `APP_RLS_POWER_STATIC_CAL_SAMPLES` | `50u` | 连续 1 s 标定样本数 | 调参 |
| 231 | app_rls_parameter.h | `APP_RLS_POWER_STATIC_K3_MIN_W` | `0.0f` | 静态功率下限 | 调参 |
| 232 | app_rls_parameter.h | `APP_RLS_POWER_KT_SCALE_NM_PER_A` | `0.018212f` | 功率 Kt 归一化尺度 | 调参 |
| 233 | app_rls_parameter.h | `APP_RLS_POWER_K1_SCALE_W_PER_RADPS` | `0.009214f` | 功率 k1 归一化尺度 | 调参 |
| 234 | app_rls_parameter.h | `APP_RLS_POWER_K2_SCALE_W_PER_A2` | `0.134873f` | 功率 k2 归一化尺度 | 调参 |
| 241 | app_rls_parameter.h | `APP_RLS_STEER_J_SCALE_KGM2` | `0.01f` | 舵向 J 归一化尺度 | 调参 |
| 242 | app_rls_parameter.h | `APP_RLS_STEER_B_SCALE_NMS_PER_RAD` | `0.1f` | 舵向 B 归一化尺度 | 调参 |
| 243 | app_rls_parameter.h | `APP_RLS_STEER_FC_SCALE_NM` | `0.1f` | 舵向 Fc 归一化尺度 | 调参 |
| 244 | app_rls_parameter.h | `APP_RLS_POWER_KT_INIT_NM_PER_A` | `0.018212f` | 功率 Kt 启动/限幅基准 | 调参 |
| 245 | app_rls_parameter.h | `APP_RLS_POWER_K1_INIT_W_PER_RADPS` | `0.009214f` | 功率 k1 启动/限幅基准 | 调参 |
| 246 | app_rls_parameter.h | `APP_RLS_POWER_K2_INIT_W_PER_A2` | `0.134873f` | 功率 k2 启动/限幅基准 | 调参 |
| 247 | app_rls_parameter.h | `APP_RLS_POWER_K3_INIT_W` | `4.237813f` | 静态 k3 初值 | 调参 |
| 248 | app_rls_parameter.h | `APP_RLS_POWER_PARAM_MIN` | `0.8f` | 功率 RLS 归一化下限 | 调参 |
| 249 | app_rls_parameter.h | `APP_RLS_POWER_PARAM_MAX` | `1.2f` | 功率 RLS 归一化上限 | 调参 |
| 251 | app_parameter.h | `APP_STEER_TEST_ENABLE` | `0u` | 1 = 使能后自动给舵向激励；当前调完关闭 | 调参 |
| 252 | app_parameter.h | `APP_STEER_TEST_SQUARE` | `1u` | 0 = 正弦，1 = 方波阶跃 | 调参 |
| 253 | app_parameter.h | `APP_STEER_TEST_AMP_RAD` | `DEG_TO_RAD(60.0f)` | 舵向测试目标幅值 (rad，舵轮侧) | 调参 |
| 254 | app_parameter.h | `APP_STEER_TEST_FREQ_HZ` | `0.25f` | 舵向激励频率 (Hz) | 调参 |
| 255 | app_parameter.h | `APP_STEER_TEST_ZERO_WHEEL_TORQUE` | `1u` | 测试期间轮向 0 力矩；推荐/当前为 1 | 调参 |
| 268 | app_parameter.h | `APP_CHASSIS_WHEEL_SPEED_LIMIT_SCALE` | `0.7f` | 横摆轮速预算占额定轮速的比例 | 调参 |
| 270 | app_parameter.h | `APP_CHASSIS_TASK_FREQ_MS` | `2u` | uint32_t；单任务周期 (ms)，500Hz | 调参 |
| 271 | app_parameter.h | `APP_CHASSIS_FORCE_DIV` | `1u` | 指令、力控和超电反馈每拍更新 (500 Hz) | 调参 |
| 272 | app_parameter.h | `APP_CHASSIS_FORCE_DIV_INIT` | `0u` | 首拍执行 | 调参 |
| 273 | app_parameter.h | `APP_CHASSIS_JZ_ID_ENABLE` | `0u` | 1 = STOP 后使能自动原地逐频辨识等效惯量，接管控制和 VOFA | 调参 |
| 278 | app_parameter.h | `APP_CHASSIS_POWER_BOOST_W` | `100u` | 额外功率档增加的负载预算 (W) | 调参 |
| 279 | app_parameter.h | `APP_CHASSIS_POWER_MARGIN_W` | `5u` | SOCP 两档统一预留功率 (W) | 调参 |
| 280 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_ENABLE` | `0u` | 1 = 四轮同步架空辨识，云台在线且模式有效非 STOP 时启动 | 调参 |
| 285 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_VEL_KP` | `0.07f` | 速度环比例增益 (N·m·s/rad) | 调参 |
| 286 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_VEL_KI` | `0.4f` | 速度环积分增益 (N·m/rad) | 调参 |
| 288 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_DT_MAX_S` | `0.004f` | PID 计算步长上限 (s) | 调参 |
| 294 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LF].friction_speed_deadband` | `0.4f` | tanh 过零速度尺度 (rad/s) | 调参 |
| 295 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_SETTLE_US` | `1000000u` | 启动静置时间 (μs) | 调参 |
| 296 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_START_SPEED_MAX` | `0.5f` | 静置结束允许的轮速上限 (rad/s) | 调参 |
| 297 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_SPEED_MAX` | `56.0f` | 轮速保护阈值 (rad/s) | 调参 |
| 298 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_CURRENT_LIMIT_A` | `3.0f` | 电机指令限流 (A) | 调参 |
| 299 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_CURRENT_TRIP_A` | `5.0f` | 电机反馈电流保护阈值 (A) | 调参 |
| 300 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_TEMP_TRIP_C` | `70` | 电机温度保护阈值 (℃) | 调参 |
| 302 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_FB_TIMEOUT_US` | `4000u` | 反馈年龄上限 (μs) | 调参 |
| 303 | app_parameter.h | `APP_CHASSIS_WHEEL_ID_MAX_GAP_US` | `5000u` | 反馈及控制间隔上限 (μs) | 调参 |
| 306 | app_parameter.h | `APP_CHASSIS_SOCP_FF_POWER_FRACTION` | `0.95f` | 前馈功率占可用预算的比例上限，0 关闭预限幅 | 调参 |
| 312 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_LB].friction_speed_deadband` | `0.4f` | tanh 过零速度尺度 (rad/s) | 调参 |
| 318 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RB].friction_speed_deadband` | `0.4f` | tanh 过零速度尺度 (rad/s) | 调参 |
| 324 | lib/wheel_id_parameter.h | `wheel_id_parameters[APP_WHEEL_RF].friction_speed_deadband` | `0.4f` | tanh 过零速度尺度 (rad/s) | 调参 |
| 325 | app_parameter.h | `APP_CHASSIS_MU_ID_ENABLE` | `0u` | 1 = 顶墙动摩擦辨识，在线 STOP 后再使能启动 | 调参 |
| 326 | app_parameter.h | `APP_CHASSIS_MU_ID_MAX_NM` | `3.00f` | 每轮轮端力矩上限 (N·m) | 调参 |
| 327 | app_parameter.h | `APP_CHASSIS_MU_ID_UP_NM_S` | `0.40f` | 力矩上限增加斜率 (N·m/s) | 调参 |
| 328 | app_parameter.h | `APP_CHASSIS_MU_ID_DOWN_NM_S` | `10.0f` | 每轮卸载斜率 (N·m/s) | 调参 |
| 329 | app_parameter.h | `APP_CHASSIS_MU_ID_TARGET_RADPS` | `2.0f` | 滑转轮端目标速度 (rad/s) | 调参 |
| 330 | app_parameter.h | `APP_CHASSIS_MU_ID_SETTLE_US` | `200000u` | 四轮连续稳速时间 (μs) | 调参 |
| 331 | app_parameter.h | `APP_CHASSIS_MU_ID_SAMPLE_US` | `500000u` | 连续采样窗口 (μs) | 调参 |
| 332 | app_parameter.h | `APP_CHASSIS_MU_ID_BAND_RADPS` | `0.50f` | 稳速允许偏差 (rad/s) | 调参 |
| 333 | app_parameter.h | `APP_CHASSIS_MU_ID_KP` | `0.28f` | 轮端速度比例增益 (N·m·s/rad) | 调参 |
| 334 | app_parameter.h | `APP_CHASSIS_MU_ID_KI` | `3.5f` | 轮端速度积分增益 (N·m/rad) | 调参 |
| 335 | app_parameter.h | `APP_CHASSIS_MU_ID_CURRENT_TRIP_A` | `11.0f` | 顶墙辨识单轮反馈过流阈值 (A) | 调参 |
| 344 | lib/wheel_id_parameter.h | `WHEEL_FRICTION_BREAK_RADPS` | `22.0f` | 轮端摩擦模型分段速度 (rad/s) | 调参 |
| 345 | app_parameter.h | `APP_CHASSIS_WHEEL_OVERSPEED_LO_MPS` | `0.15f` | 超速量开始降权 (m/s) | 调参 |
| 346 | app_parameter.h | `APP_CHASSIS_WHEEL_OVERSPEED_HI_MPS` | `0.50f` | 超速量饱和 (m/s) | 调参 |
| 347 | app_parameter.h | `APP_CHASSIS_WHEEL_LOAD_LO_N` | `3.0f` | 低负载证据饱和 (N) | 调参 |
| 348 | app_parameter.h | `APP_CHASSIS_WHEEL_LOAD_HI_N` | `8.0f` | 低负载证据消失 (N) | 调参 |
| 349 | app_parameter.h | `APP_CHASSIS_WHEEL_WEIGHT_MAX` | `10.0f` | 轮向和侧向共用的重分配权重上限 | 调参 |
| 350 | app_parameter.h | `APP_CHASSIS_WHEEL_PEER_LO_MPS` | `0.08f` | 第二小残差低于此值时完整采用双向评分 (m/s) | 调参 |
| 351 | app_parameter.h | `APP_CHASSIS_WHEEL_PEER_HI_MPS` | `0.12f` | 第二小残差达到此值时关闭双向残差分支 (m/s) | 调参 |
| 352 | app_parameter.h | `APP_CHASSIS_WHEEL_FAST_LO_MPS` | `0.8f` | 超速量开始上调外力阈值 (m/s) | 调参 |
| 353 | app_parameter.h | `APP_CHASSIS_WHEEL_FAST_HI_MPS` | `2.0f` | 超速量达到高速阈值 (m/s) | 调参 |
| 354 | app_parameter.h | `APP_CHASSIS_WHEEL_FAST_LOAD_LO_N` | `10.0f` | 高速空转低负载阈值 (N) | 调参 |
| 355 | app_parameter.h | `APP_CHASSIS_WHEEL_FAST_LOAD_HI_N` | `20.0f` | 高速空转满载保护阈值 (N) | 调参 |
| 356 | app_parameter.h | `APP_CHASSIS_WHEEL_FRICTION_FLOOR` | `0.05f` | 有效摩擦圆半径最低比例 | 调参 |
| 360 | app_parameter.h | `APP_CHASSIS_WHEEL_SPIN_LO_MPS` | `0.40f` | 高速空转风险起点 (m/s) | 调参 |
| 361 | app_parameter.h | `APP_CHASSIS_WHEEL_SPIN_HI_MPS` | `0.80f` | 高速空转风险饱和点 (m/s) | 调参 |
| 362 | app_parameter.h | `APP_CHASSIS_WHEEL_SPIN_REF_HI_N` | `15.0f` | 第二大轮向外力绝对值达到此值时完全采用负载参考 (N) | 调参 |
| 363 | app_parameter.h | `APP_CHASSIS_WHEEL_SPIN_DRIVE_N` | `5.0f` | 同向轮力请求达到此值时完全采用高速空转风险 (N) | 调参 |
| 364 | app_rls_parameter.h | `APP_RLS_POWER_LAMBDA` | `0.999f` | 功率 RLS 遗忘因子 | 调参 |
| 365 | app_rls_parameter.h | `APP_RLS_POWER_P_INIT` | `100.0f` | 功率 RLS 初始协方差对角值 | 调参 |
| 366 | app_rls_parameter.h | `APP_RLS_POWER_P_MIN` | `1.0e-9f` | 功率 RLS 协方差对角下限 | 调参 |
| 367 | app_rls_parameter.h | `APP_RLS_POWER_P_MAX` | `1.0e6f` | 功率 RLS 协方差对角上限 | 调参 |
| 368 | app_rls_parameter.h | `APP_RLS_POWER_INNOVATION_LIMIT_W` | `0.0f` | 功率 RLS 新息限幅 (W)，0 关闭 | 调参 |

## 优化算法设置

| # | 文件 | 参数 | 当前值 | 代码注释/备注 | 来源 |
|---:|---|---|---|---|---|
| 99 | app_parameter.h | `APP_CHASSIS_CONTROL_OBS_SOURCE` | `APP_CHASSIS_CONTROL_OBS_FUSED` |  | 优化算法设置 |
| 217 | app_parameter.h | `CHASSIS_ALLOCATOR_OUTPUT_SELECT` | `CHASSIS_ALLOCATOR_OUTPUT_SOCP` | 惯量辨识时使用 MIN_NORM | 优化算法设置 |
| 220 | app_parameter.h | `APP_CHASSIS_ALLOC_LOAD_TRANSFER` | `1u` | 启用纵横向加速度载荷转移 | 优化算法设置 |

## SW

| # | 文件 | 参数 | 当前值 | 代码注释/备注 | 来源 |
|---:|---|---|---|---|---|
| 1 | robot_def.h | `CHASSIS_HALF_LEN` | `0.1535f` |  | SW |
| 2 | robot_def.h | `CHASSIS_HALF_WIDTH` | `0.1535f` |  | SW |
| 3 | robot_def.h | `CHASSIS_WHEEL_RADIUS` | `0.05025f` |  | SW |
| 6 | robot_def.h | `CHASSIS_IMU_X_AXIS_X` | `(1.0f)` |  | SW |
| 7 | robot_def.h | `CHASSIS_IMU_X_AXIS_Y` | `(0.0f)` |  | SW |
| 8 | robot_def.h | `CHASSIS_IMU_X_AXIS_Z` | `(0.0f)` |  | SW |
| 9 | robot_def.h | `CHASSIS_IMU_Y_AXIS_X` | `(0.0f)` |  | SW |
| 10 | robot_def.h | `CHASSIS_IMU_Y_AXIS_Y` | `(-1.0f)` |  | SW |
| 11 | robot_def.h | `CHASSIS_IMU_Y_AXIS_Z` | `(0.0f)` |  | SW |
| 12 | robot_def.h | `CHASSIS_IMU_Z_AXIS_X` | `(0.0f)` |  | SW |
| 13 | robot_def.h | `CHASSIS_IMU_Z_AXIS_Y` | `(0.0f)` |  | SW |
| 14 | robot_def.h | `CHASSIS_IMU_Z_AXIS_Z` | `(-1.0f)` |  | SW |
| 15 | robot_def.h | `CHASSIS_IMU_POS_X` | `(+0.049623f)` | SW 机械读数 (mm→m) | SW |
| 16 | robot_def.h | `CHASSIS_IMU_POS_Y` | `(+0.133199f)` | SW 机械读数 (mm→m) | SW |
| 17 | robot_def.h | `CHASSIS_IMU_POS_Z` | `(0.0f)` | z=0 暂定；SW 机械读数 (mm→m) | SW |
| 61 | robot_def.h | `APP_WHEEL_GEAR_RATIO` | `(268.0f / 17.0f)` | 自研减速箱 | SW |
| 62 | robot_def.h | `APP_STEER_GEAR_RATIO` | `1.0f` | GM6020 直驱 | SW |

## 标定零点

| # | 文件 | 参数 | 当前值 | 代码注释/备注 | 来源 |
|---:|---|---|---|---|---|
| 18 | robot_def.h | `yaw_hole_encoder_max` | `(-2.28993287f)` | 过洞右（正）最远单圈读数 | 标定零点 |
| 19 | robot_def.h | `yaw_hole_encoder_min` | `(-2.72376823f)` | 过洞左（负）最远单圈读数 | 标定零点 |
| 23 | robot_def.h | `MOTOR_STEER_LF_OFFSET` | `2.63921404f` | 左前 | 标定零点 |
| 24 | robot_def.h | `MOTOR_STEER_LB_OFFSET` | `0.685689449f` | 左后 | 标定零点 |
| 25 | robot_def.h | `MOTOR_STEER_RB_OFFSET` | `4.6947484f` | 右后 | 标定零点 |
| 26 | robot_def.h | `MOTOR_STEER_RF_OFFSET` | `1.55929148f` | 右前 | 标定零点 |
| 27 | robot_def.h | `MOTOR_STEER_LF_DIR` | `(-1)` |  | 标定零点 |
| 28 | robot_def.h | `MOTOR_STEER_LB_DIR` | `(-1)` |  | 标定零点 |
| 29 | robot_def.h | `MOTOR_STEER_RB_DIR` | `(-1)` |  | 标定零点 |
| 30 | robot_def.h | `MOTOR_STEER_RF_DIR` | `(-1)` |  | 标定零点 |
| 31 | robot_def.h | `MOTOR_WHEEL_LF_DIR` | `(1)` |  | 标定零点 |
| 32 | robot_def.h | `MOTOR_WHEEL_LB_DIR` | `(1)` |  | 标定零点 |
| 33 | robot_def.h | `MOTOR_WHEEL_RB_DIR` | `(1)` |  | 标定零点 |
| 34 | robot_def.h | `MOTOR_WHEEL_RF_DIR` | `(1)` |  | 标定零点 |

## 测量

| # | 文件 | 参数 | 当前值 | 代码注释/备注 | 来源 |
|---:|---|---|---|---|---|
| 63 | robot_def.h | `APP_CHASSIS_MASS_LF` | `3.5f` |  | 测量 |
| 64 | robot_def.h | `APP_CHASSIS_MASS_LB` | `3.5f` |  | 测量 |
| 65 | robot_def.h | `APP_CHASSIS_MASS_RB` | `3.5f` |  | 测量 |
| 66 | robot_def.h | `APP_CHASSIS_MASS_RF` | `3.5f` |  | 测量 |

## 常量计算量

> 原 `常量`、`计算量`、`计算`、`计算值` 合并到此；其中 `APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N` 单独标记为 `参数计算量`。

| # | 文件 | 参数 | 当前值 | 代码注释/备注 | 来源 |
|---:|---|---|---|---|---|
| 20 | robot_def.h | `ROBOT_WRAP_PI(x)` | `(((x) > M_PI) ? ((x) - M_2PI) : (((x) < -M_PI) ? ((x) + M_2PI) : (x)))` |  | 常量计算量 |
| 21 | robot_def.h | `YAW_HOLE_MID` | `ROBOT_WRAP_PI(yaw_hole_encoder_min + 0.5f * ROBOT_WRAP_PI(yaw_hole_encoder_max - yaw_hole_encoder_min))` |  | 常量计算量 |
| 22 | robot_def.h | `chassis_gimbal_offset` | `YAW_HOLE_MID` | 约 -2.50685 rad；与 gimbal 的 YAW_HOLE_MID 同值 | 常量计算量 |
| 67 | robot_def.h | `APP_CHASSIS_MASS_ALL` | `(APP_CHASSIS_MASS_LF + APP_CHASSIS_MASS_LB + APP_CHASSIS_MASS_RB + APP_CHASSIS_MASS_RF)` |  | 常量计算量 |
| 76 | app_parameter.h | `APP_CHASSIS_MS_TO_S` | `0.001f` | 任务 dt (ms) → 控制 dt (s) | 常量计算量 |
| 96 | app_parameter.h | `IMU_TILT_ABNORMAL_RAD` | `DEG_TO_RAD(IMU_TILT_ABNORMAL_DEG)` |  | 常量计算量 |
| 97 | app_parameter.h | `APP_CHASSIS_CONTROL_OBS_INDEPENDENT` | `0u` |  | 常量计算量 |
| 98 | app_parameter.h | `APP_CHASSIS_CONTROL_OBS_FUSED` | `1u` |  | 常量计算量 |
| 183 | app_parameter.h | `APP_CHASSIS_GRAVITY` | `9.81f` | m/s² | 常量计算量 |
| 213 | app_parameter.h | `CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM` | `1` |  | 常量计算量 |
| 214 | app_parameter.h | `CHASSIS_ALLOCATOR_COMPUTE_SOCP` | `1` | 力控有效时每拍计算 SOCP（500Hz） | 常量计算量 |
| 215 | app_parameter.h | `CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM` | `0` |  | 常量计算量 |
| 216 | app_parameter.h | `CHASSIS_ALLOCATOR_OUTPUT_SOCP` | `1` |  | 常量计算量 |
| 219 | app_parameter.h | `APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N` | `(M3508_MAX_CURRENT_A * APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO / CHASSIS_WHEEL_RADIUS)` | 约 125.5N；M3508 20A × Kt × gear / R | 参数计算量 |
| 263 | robot_def.h | `CHASSIS_CORNER_RADIUS` | `sqrtf(CHASSIS_HALF_LEN * CHASSIS_HALF_LEN + CHASSIS_HALF_WIDTH * CHASSIS_HALF_WIDTH)` | 约 0.21708m | 参数计算量 |
| 264 | robot_def.h | `CHASSIS_WHEEL_RATED_RADPS` | `(RPM_TO_RADPS(M3508_RATED_SPEED_RPM) / APP_WHEEL_GEAR_RATIO)` | 约 60.35 rad/s | 参数计算量 |
| 265 | robot_def.h | `CHASSIS_WHEEL_NO_LOAD_RADPS` | `(RPM_TO_RADPS(M3508_NO_LOAD_SPEED_RPM) / APP_WHEEL_GEAR_RATIO)` | 约 62.44 rad/s | 参数计算量 |
| 266 | robot_def.h | `GM6020_NO_LOAD_RADPS` | `(RPM_TO_RADPS(GM6020_NO_LOAD_SPEED_RPM) / APP_STEER_GEAR_RATIO)` | 约 33.5 rad/s | 参数计算量 |
| 267 | app_parameter.h | `APP_CHASSIS_GYRO_W_MAX` | `MIN(APP_CHASSIS_WHEEL_SPEED_LIMIT_SCALE * CHASSIS_WHEEL_RADIUS * CHASSIS_WHEEL_RATED_RADPS / CHASSIS_CORNER_RADIUS, GM6020_NO_LOAD_RADPS)` | 平动为零时约 9.78 rad/s，运行时按上拍实测平动速度调整目标上限 | 参数计算量 |

## 不重要

> 含 `IMU_TILT_ABNORMAL_DEG`（已改标不重要）以及 RLS VOFA 帧配置；当前无待删除项。

| # | 文件 | 参数 | 当前值 | 代码注释/备注 | 来源 |
|---:|---|---|---|---|---|
| 42 | robot_def.h | `CHASSIS_IMU_SPI` | `SPI_BMI088` |  | 不重要 |
| 43 | robot_def.h | `CHASSIS_IMU_CS_ACCEL` | `GPIO_BMI088_CS_ACCEL` |  | 不重要 |
| 44 | robot_def.h | `CHASSIS_IMU_CS_GYRO` | `GPIO_BMI088_CS_GYRO` |  | 不重要 |
| 45 | robot_def.h | `CHASSIS_IMU_INT_ACCEL` | `GPIO_BMI088_INT_ACCEL` |  | 不重要 |
| 46 | robot_def.h | `CHASSIS_IMU_INT_GYRO` | `GPIO_BMI088_INT_GYRO` |  | 不重要 |
| 47 | robot_def.h | `APP_CHASSIS_COMM_CAN` | `CAN_2` |  | 不重要 |
| 48 | robot_def.h | `APP_CHASSIS_YAW_CAN` | `CAN_2` |  | 不重要 |
| 49 | robot_def.h | `APP_CHASSIS_WHEEL_CAN` | `CAN_1` |  | 不重要 |
| 50 | robot_def.h | `APP_CHASSIS_STEER_CAN` | `CAN_3` |  | 不重要 |
| 51 | robot_def.h | `APP_WHEEL_ID_LF` | `1u` |  | 不重要 |
| 52 | robot_def.h | `APP_WHEEL_ID_LB` | `2u` |  | 不重要 |
| 53 | robot_def.h | `APP_WHEEL_ID_RB` | `3u` |  | 不重要 |
| 54 | robot_def.h | `APP_WHEEL_ID_RF` | `4u` |  | 不重要 |
| 55 | robot_def.h | `APP_STEER_ID_LF` | `1u` |  | 不重要 |
| 56 | robot_def.h | `APP_STEER_ID_LB` | `2u` |  | 不重要 |
| 57 | robot_def.h | `APP_STEER_ID_RB` | `3u` |  | 不重要 |
| 58 | robot_def.h | `APP_STEER_ID_RF` | `4u` |  | 不重要 |
| 75 | app_parameter.h | `APP_CHASSIS_LOG_BUF_SIZE` | `20u` |  | 不重要 |
| 77 | app_parameter.h | `APP_IMU_DAEMON_RELOAD_MS` | `20u` |  | 不重要 |
| 85 | app_parameter.h | `APP_IMU_SPI_TIMEOUT_MS` | `10u` |  | 不重要 |
| 95 | app_parameter.h | `IMU_TILT_ABNORMAL_DEG` | `45.0f` |  | 不重要 |
| 100 | app_parameter.h | `APP_CHASSIS_OBS_FEEDBACK_TIMEOUT_US` | `100000u` |  | 不重要 |
| 123 | app_parameter.h | `APP_CHASSIS_VOFA_CH_NUM` | `118u` | SOCP_CHECK 单轮观测和四拍状态（其他常规帧 67u） | 不重要 |
| 124 | app_parameter.h | `APP_CHASSIS_VOFA_SEND_DIV` | `4u` | uint8_t；SOCP_CHECK 125Hz，其他帧 2u 对应 250Hz | 不重要 |
| 125 | app_parameter.h | `APP_CHASSIS_VOFA_FRAME_OBSERVER` | `0` |  | 不重要 |
| 126 | app_parameter.h | `APP_CHASSIS_VOFA_FRAME_CONTROL` | `1` |  | 不重要 |
| 127 | app_parameter.h | `APP_CHASSIS_VOFA_FRAME_SELECT` | `APP_CHASSIS_VOFA_FRAME_SOCP_CHECK` | SOCP 闭环实车验证帧 | 不重要 |
| 128 | app_parameter.h | `APP_IMU_VOFA_BASE_CH` | `26u` |  | 不重要 |
| 129 | app_parameter.h | `APP_IMU_VOFA_ENABLE` | `0u` |  | 不重要 |
| 130 | app_parameter.h | `APP_CHASSIS_YAW_DM_CAN_ID` | `0x001u` |  | 不重要 |
| 131 | app_parameter.h | `APP_CHASSIS_YAW_DM_MASTER_ID` | `0x011u` |  | 不重要 |
| 132 | app_parameter.h | `APP_CHASSIS_YAW_DM_POS_MAX` | `M_PI` |  | 不重要 |
| 133 | app_parameter.h | `APP_CHASSIS_YAW_DM_VEL_RANGE` | `30.0f` |  | 不重要 |
| 134 | app_parameter.h | `APP_CHASSIS_YAW_DM_T_RANGE` | `10.0f` |  | 不重要 |
| 135 | app_parameter.h | `APP_CHASSIS_YAW_DM_TIMEOUT_MS` | `1u` |  | 不重要 |
| 136 | app_parameter.h | `APP_CHASSIS_YAW_DM_RELOAD_COUNT` | `0u` |  | 不重要 |
| 140 | app_parameter.h | `APP_STEER_DT_MAX_S` | `0.01f` |  | 不重要 |
| 142 | app_parameter.h | `APP_STEER_VOFA_ENABLE` | `0u` |  | 不重要 |
| 151 | app_parameter.h | `APP_CHASSIS_COMM_TX_ID` | `0x110u` |  | 不重要 |
| 152 | app_parameter.h | `APP_CHASSIS_COMM_RX_ID` | `0x100u` |  | 不重要 |
| 153 | app_parameter.h | `APP_CHASSIS_COMM_CAN_TIMEOUT_MS` | `1u` |  | 不重要 |
| 154 | app_parameter.h | `APP_CHASSIS_COMM_DAEMON_RELOAD_MS` | `10u` |  | 不重要 |
| 155 | app_parameter.h | `APP_CHASSIS_MOTOR_DAEMON_RELOAD_MS` | `100u` |  | 不重要 |
| 156 | app_parameter.h | `APP_CHASSIS_MOTOR_CAN_TIMEOUT_MS` | `1u` |  | 不重要 |
| 157 | app_parameter.h | `APP_CHASSIS_SUPER_CAP_TX_ID` | `0x061u` |  | 不重要 |
| 158 | app_parameter.h | `APP_CHASSIS_SUPER_CAP_RX_ID` | `0x052u` |  | 不重要 |
| 159 | app_parameter.h | `APP_CHASSIS_SUPER_CAP_CAN_TIMEOUT_MS` | `1u` |  | 不重要 |
| 160 | app_parameter.h | `APP_CHASSIS_SUPER_CAP_DAEMON_RELOAD_MS` | `100u` |  | 不重要 |
| 161 | app_parameter.h | `APP_CHASSIS_SUPER_CAP_SEND_PERIOD_MS` | `20u` |  | 不重要 |
| 162 | app_parameter.h | `APP_CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W` | `75u` | 超电裁判输入预算 (W) | 不重要 |
| 212 | app_parameter.h | `APP_CHASSIS_YAW_FB_TIMEOUT_US` | `100000u` | yaw DM4310 反馈新鲜度窗口 | 不重要 |
| 221 | app_parameter.h | `APP_CHASSIS_VOFA_FRAME_RLS` | `2` | RLS 专用帧 | 不重要 |
| 250 | app_parameter.h | `APP_CHASSIS_VOFA_FRAME_STEER` | `3` | 舵向三级 PID 调试帧 | 不重要 |
| 269 | app_parameter.h | `APP_CHASSIS_VOFA_FRAME_TASK` | `4` | 每任务耗时/CPU/栈诊断帧 | 不重要 |
