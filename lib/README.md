# 底盘应用算法与框架接口

## 应用专用算法

- [四轮架空辨识](wheel_id.c) 和 [顶墙动摩擦辨识](mu_id.c) 分别使用 `APP_CHASSIS_WHEEL_ID_ENABLE` 和 `APP_CHASSIS_MU_ID_ENABLE` 选择。
- [轮端参数](wheel_id_parameter.h) 保存四轮惯量、正反向两段摩擦、外力观测滤波参数和轮端前馈投影。
- [可输出度](wheel_availability.h) 根据单轮外力和轮心速度残差调整有效摩擦半径、重分配权重和前馈。
- [舵向 RLS](lib_rls_steer.c) 与 [整车 Jz 辨识](lib_chassis_jz_id.c) 使用本车的控制和采样约定。

## 观测与控制

[底盘任务](../app_chassis/app_chassis.c) 依次读取 [BMI088 姿态](../app_chassis/chassis_imu.c)、更新 [融合 ESKF](../BetaRobot/lib/lib_chassis_eskf/README.md)、执行 [闭环力控](../app_chassis/chassis_force_ctrl.c)，最后调用力矩分配库并检查输出。运动学、融合和 SOCP 共用轮序 LF、LB、RB、RF 和同一份几何配置。

`APP_CHASSIS_CONTROL_OBS_SOURCE` 默认选融合结果。独立模式使用 IMU 姿态、机体系角速度及轮速正解。融合输出中的 `fn_dynamic` 为静态载荷乘以置信度，供诊断。SOCP 使用闭环控制器的静态载荷与加速度载荷转移，再按可输出度调整摩擦圆。

| 调试变量 | 内容 |
|---|---|
| `s_bmi088_eskf.data` | 独立姿态、陀螺及加速度 |
| `s_chassis_state` | 当前轮速、舵角 |
| `g_chassis_eskf.data` | 融合姿态与速度、各轮残差和置信度 |
| `s_feedback` | 本拍选用的反馈 |
| `s_chassis_force_ctrl.data` | 广义力、前馈和法向载荷 |
| `s_socp_out_latest`、`s_alloc_ok` | 原始求解结果和输出许可 |

在应用根目录运行 `bash lib/tools/test_chassis_eskf.sh` 验证融合和倾角收敛。观测帧通道布局见 `ChassisVofaEstimateSend`，分析工具在 [tools](tools)。

## 框架库

- [四轮 SOCP 分配器](../BetaRobot/lib/lib_chassis_torque_alloc/README.md) 根据轮荷、舵角、力矩与功率约束分配轮力。
- [电机动力学](../BetaRobot/lib/lib_motor_dynamics/README.md) 计算分段摩擦、惯量前馈与外力。轮位标定和车体加速度投影留在 [wheel_id_parameter.h](wheel_id_parameter.h)。
- [电机功率](../BetaRobot/lib/lib_motor_power/README.md) 计算功率并辨识参数。应用传入四轮电流、转速和超电功率，辨识结果参与 SOCP 功率约束。

RLS 调度、门控、标定窗口和归一化尺度见 `app_rls_parameter.h`。逐频惯量辨识见 [调试指南](../docs/tuning_guide.md)。

| 模块 | RLS 辨识 | 先手填/不参与 RLS | 需要的数据 |
|---|---|---|---|
| `lib_motor_power` | `Kt_w`、`k1`、`k2` | `k3_idle`（启动静止自动标定）、初始物理值、RLS 参数、`update_enable` | 超容功率（只含 4 轮向）、4 轮向电流/速度 |
| `lib_rls_steer` | 4 路舵向各自的 `J`、`B`、`Fc` | `Kt_steer`、`bias`、初始值、alpha 由调用方提供 | 4 个舵电机的电流、速度、角加速度 |

## 模型

```text
功率：
P = Kt_w·Σ_wheel(I·ω) + k1·Σ_wheel|ω| + k2·Σ_wheel I² + k3

舵向：
Kt_steer·I - bias = J·alpha + B·omega + Fc·sign(omega)
```

## 接口

功率模型用 `LIB_MOTOR_POWER_INSTANCE_DEF` 分配实例，由应用填写 `LibMotorPowerConfig_s`，依次调用 `LibMotorPowerInit`、`LibMotorPowerUpdate`。舵向模型沿用 `LibRlsSteer` 系列接口。当前功率拟合开启，舵向拟合关闭。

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
- 功率模型的最新参数用于后续控制拍，舵向模型仅供诊断；
- RLS 数据通过 67ch RLS VOFA 帧输出（`APP_CHASSIS_VOFA_FRAME_SELECT=RLS`）：
  - CH1~4 功率 Kt_w/k1/k2/k3（k3 为手动静态项）；
  - CH5~10 整车 Jz/尺度离线诊断：w_cmd、w_fb、w_imu、w_fwd、Mz_actual、Mz_cmd；
  - CH14~25 舵向 LF/LB/RB/RF 的 J/B/Fc；
  - CH26 功率更新计数；CH30~33 舵向更新计数；
  - CH34 power valid；CH36 steer valid_mask；CH37 power frozen；CH39 steer frozen mask；
  - CH40~43 功率静态标定诊断；CH44~48 功率预测；
  - CH65~67 CPU。
- 普通固件记录 Jz 诊断时切到 RLS，记录控制量时切 CONTROL。`APP_CHASSIS_JZ_ID_ENABLE=1` 自动改发专用辨识帧。
