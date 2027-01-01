# 全舵底盘调参、辨识与 RLS 调试指南

> 适用对象：当前 4 舵轮底盘（4×M3508 轮向 + 4×GM6020_V 舵向 + BMI088 + YQ2027 超级电容），以及后续同架构新车的 bring-up。
>
> 本文不替代参数表：[parameter_source_table.md](parameter_source_table.md) 记录“每个宏是什么、当前值、来源”；本文回答“**先调什么、怎么激励、看什么数据、用哪个脚本、怎么判断能不能进入下一步**”。
>
> 相关文档：
> - 参数来源/RLS 依赖说明：[parameter_sources_and_rls.md](parameter_sources_and_rls.md)
> - 当前硬件下的 RLS/辨识可行性：[rls_plan_and_data_analysis.md](rls_plan_and_data_analysis.md)
> - 控制目标与力矩分解：[../ob_chassis/1/control.md](../ob_chassis/1/control.md)
>
> 以下命令默认在**工作区根目录** `yq_2027_all_rudder/` 下执行；日志统一放在 `data/<批次>/`。

---

## 0. 先给结论：处理顺序

### 0.1 关键路径（阻塞控制，必须按顺序）

```text
0 安全/机械检查
      ↓
1 测量（质量分布、总质量、几何/传动核对）
      ↓
2 IMU 辨识 + ESKF/观测器调参
      ↓
3 运动学/舵零位/方向核对 + 主机端自检
      ↓
4 舵向三级 PID（电流 → 速度 → 角度）
      ↓
5 力控（前馈 → w 内环 → yaw 外环 → vx/vy 矢量速度环）
```

### 0.2 并行/后续环节（不阻塞当前控制，但必须等基础稳定）

```text
6 功率 RLS（最早可做，简单、无额外传感器）
      ↓
7 舵向 RLS（舵向环稳定后，抬轮做激励）
      ↓
8 整车等效 Jz 逐频辨识（自动原地旋转 + 辨识专用帧）
      ↓
9 分配器 μ / 质心高度 / SOCP 接入（当前新 SOCP 不送电机，放最后）
```

### 0.3 为什么是这个顺序

1. **测量在控制之前**：`APP_CHASSIS_MASS_*` 同时进入质量前馈、法向支持力和 RLS 初值；质量错了，后面 PID 只是在补偿一个错误的模型。
2. **IMU/ESKF 在控制之前**：`vx/vy/w` 反馈来自观测器。观测器尺度、零偏、姿态错了，速度环/角速度环调得再好也只是追错反馈。
3. **舵向在力控之前**：力分配使用**当前/预测舵角**；舵角不跟随，力方向就不对，力控会表现为“增益怎么调都别扭”。
4. **先内环后外环**：舵向 `电流 → 速度 → 角度`；底盘 `w 内环 → yaw 角度外环`；`vx/vy` 是并行速度环，但要在 `w=0` 的低耦合工况下单独调。
5. **先前馈后 PID**：质量/坡度/惯量前馈先把模型项吃掉，PID 只修残差；前馈符号、尺度没确认就上大增益，容易把问题掩盖成积分饱和/振荡。整车广义摩擦前馈和摩擦模型参数已移除。
6. **RLS 放后面**：当前保留的功率/舵向 RLS 输出**都还没有写回控制**；它们不会让车立刻变好，但需要干净、稳定的工况数据。功率 RLS 最简单，可先做；舵向 RLS 要抬轮。整车 Jz 使用独立的逐频拟合。
7. **SOCP 摩擦圆**在普通模式下影响实际轮矩。先验证车体水平加速度、载荷转移和各轮置信度，再调整 `APP_CHASSIS_ALLOC_MU`。

> 当前已知的尺度风险：`data/1` 的转动试验中 IMU 陀螺 z 比轮速正解 w 高约 7%；`data/6` 干净变速旋转/原位小陀螺仍见约 9%。在调 `w`/`vx`/`vy` 之前，先做第 2.5 节的“尺度一致性核对”，否则反馈尺度误差会直接变成速度环稳态误差或 yaw 漂移。

---

## 1. 当前基线和数据入口

### 1.1 当前代码开关（2026-12-17）

| 开关 | 当前值 | 含义 |
|---|---|---|
| `APP_CHASSIS_VOFA_FRAME_SELECT` | `SOCP_CHECK` | 闭环验证帧，125 Hz |
| 任务频率（app_parameter.h） | 500 Hz | `APP_CHASSIS_TASK_FREQ_MS=2u`、`APP_CHASSIS_FORCE_DIV=1u`、`APP_CHASSIS_FORCE_DIV_INIT=0u`。指令、力控、观测、舵向、分配和超电反馈每拍更新 |
| `CHASSIS_ALLOCATOR_COMPUTE_SOCP` | `1` | 普通模式每个有效控制拍求解 SOCP 并下发轮矩 |
| `APP_CHASSIS_SOCP_BUDGET_US` | `1000u` | 从模型准备开始的软预算；每个 Newton 步前检查，不是硬截止时间 |
| `APP_CHASSIS_SOCP_STRUCTURED_IPM` / `APP_CHASSIS_SOCP_PRUNE_TORQUE_BOUNDS` / `APP_CHASSIS_SOCP_SPARSE_RESIDUALS` | `1u` / `1u` / `1u` | 启用结构化分块、冗余力矩约束裁剪和稀疏残差 |
| `APP_CHASSIS_SOCP_MAX_ITER` | `16u` | 联合目标单次 IPM 的 Newton 步数上限 |
| `APP_STEER_TEST_ENABLE` | `0` | 舵向调试自动激励；当前调完关闭 |
| `APP_IMU_VOFA_ENABLE` | `0` | IMU 标定块关闭；做零偏/安装角标定时临时打开 |
| `APP_CHASSIS_VOFA_CH_NUM` | `118` | SOCP_CHECK 单轮观测及连续四拍求解状态，控制/观测器/RLS/STEER 帧为 67 |
| `APP_RLS_POWER_UPDATE_ENABLE` | `1` | 功率 RLS 在跑 |
| `APP_RLS_STEER_UPDATE_ENABLE` | `0` | 舵向 RLS 暂停 |
| `APP_CHASSIS_CONTROL_OBS_SOURCE` | `FUSED` | 控制反馈用 6+n 融合 ESKF |
| `CHASSIS_ALLOCATOR_OUTPUT_SELECT` | `MIN_NORM` | 送电机的是最小范数；SOCP 不参与控制 |
| `APP_STEER_PREDICT_IN_CONTROL` | `1` | 力分配用匀速预测舵角（CV）；加速度模型只观测 |

### 1.2 VOFA 帧怎么选

同一个 67 通道串口流，一次只能发一种帧。切换 `APP_CHASSIS_VOFA_FRAME_SELECT` 后重新编译烧录：

| 要做什么 | 帧 | 通道用途 |
|---|---|---|
| IMU 零偏/安装角标定 | `CONTROL` 或 `OBSERVER`（**不能用 RLS**） | 另开 IMU 标定块，见 2.1 |
| 观测器/ESKF 调参 | `OBSERVER` | ESKF A/B 对照、置信度、加速度、轮速正解、舵角 |
| 力控 PID/前馈 | `CONTROL` | W、命令/反馈、yaw 环、N、舵角、最小范数/ SOCP 输出、前馈、w/yaw PID |
| 功率/舵向 RLS + Jz 诊断 | `RLS` | 参数、更新计数、valid/frozen、功率静态标定、功率预测；CH5~10 Jz 诊断数据 |
| 舵向三级 PID | `STEER` | 4 舵的 target/actual/三级 PID 输出/误差/电流/电压 + 测试激励状态 |
| 每任务耗时/栈诊断 | `TASK` | 每个 task 的 last_exec_us、1s CPU%、栈高水位 used/total/%、系统忙 |

**TASK 帧通道（当前为任务耗时/栈诊断）**

- CH1 `task_count`，CH2 `task_skip_cnt`，CH3 系统忙%，CH4 `stack_free_min_words`
- CH5~9 chassis_task（力控、SOCP 均为 500Hz），CH10~14 daemon_task，CH20~24 IDLE，CH27~31 defaultTask：每组依次 `last_exec_us` / 最近 1s CPU% / 栈已用字节 / 栈总字数 / 栈已用%。栈为历史高水位；IDLE 和 defaultTask 不测 `last_exec_us`。
- CH15/16 本次和历史最大 IPM 耗时 µs，只计 `LibIpmSolveWithBlock`，快路径本次为 0。CH17/18 上一个有有效解的 VOFA 发送拍的求解序号和 Chassis 整拍耗时 µs（含 VOFA）。CH19 第一阶段迭代数达到上限的累计次数，含最后一步收敛的情况。
- CH25 `stack_overflow_cnt`，CH26 统计窗口 ms；CH65~67 为 chassis last_exec_us / chassis CPU% / system busy%。SOCP 关闭时 CH15~19、CH32~59、CH61~63 全 0。
- CH32 完成求解的累计次数（含快路径和回退），CH33 本次是否快路径，CH34 最近一次求解耗时 µs，CH35/36 快路径/回退累计次数。
- CH37~39 本次 stage1~3 迭代数（含重试），CH40 重试次数，CH41 回退（0 无、1 用 stage1、2 用 stage2、3 零力、4 解析缩放），CH42 已发布结果有效，CH43/44 `k_xy` / `k_z`，CH45 功率约束启用。
- CH46/47 全部已完成求解耗时超过 1/2 ms 的累计次数（旧版为 10/40 ms），CH48~50 各阶段累计迭代数，CH51 累计重试次数。
- CH52 最小范数候选解超限位掩码：0 快路径，转矩 1、摩擦圆 2、功率 4 按位或，7 三类同时超限，8 其他原因无法评估。CH57~59 分别累计三类超限次数（可重叠），CH62 累计三类同时超限次数。
- CH53 本次预算中止阶段（0 未中止，1~3 对应各阶段），CH54~56 分阶段累计预算中止次数。CH61 累计零力回退次数，已计入 CH36。
- CH60 所有 Chassis 拍执行超过周期（当前 2 ms）的累计次数。CH63/64 分别为启动以来 SOCP 和 Chassis 整拍的最大耗时 µs。CH60/64 由任务框架每拍更新，不依赖 VOFA 是否发出。
- `APP_CHASSIS_SOCP_JOINT_YAW_WEIGHT=0.5f` 时单次联合求解，CH37/48/54 对应本次迭代、累计迭代和累计预算中止；后两阶段及重试计数应为 0。解析缩放回退次数为 `ΔCH36 - ΔCH61`。权重设为 0 切回三级字典序。

> 在首个有效力控拍后，SOCP 每 2 ms 用最新舵角、轮速和功率模型求解；广义力和法向力也在当拍更新。失能或舵向屏蔽时暂停，恢复后等新的有效力控拍。VOFA 仍为 250Hz，连续有效时相邻 CH32 通常相差 2；用 ΔCH32 / 采集秒数核对频率。按 CH42=1、CH32 去重，将后续行的 CH17 与该行 CH32 匹配，再读取对应的 CH18。DWT 计时含中断，CH34 包括建模、IPM 和回退。先台架检查 CH54（软预算中止）、CH60（整拍超时）是否增长，CH63/64 覆盖未采样拍的峰值。

> 注意：`ChassisVofaRlsSend` 会把 `1..VOFA_CHANNELS` 全部清零后再填参数；如果临时把 IMU 标定块放在 68 通道以后，**必须选 CONTROL 或 OBSERVER 帧**，否则 IMU 块会被 RLS 帧清零。

### 1.3 调参参数分组（和参数表对应）

参数表里有 116 个 `调参` 项；按本文阶段分组如下。表中 `rls` 组是离线辨识参数，`舵向rls` 是 6 个预测宏；功率 RLS 的宏目前归在 `调参`（`APP_RLS_POWER_*`），后续如按来源管理可单独改标 `功率rls`。

| 分组 | 代表宏 | 主要进入 | 本文阶段 |
|---|---|---|---|
| IMU 驱动配置 | `APP_IMU_ACC_RANGE/BWP/ODR`、`APP_IMU_GYRO_RANGE/CONF`、`APP_IMU_WORK_MODE/SPI_MODE` | IMU 驱动/姿态 | 2（多数只需确认量程/带宽） |
| IMU ESKF | `APP_IMU_Q_ATT/Q_BG/R_ACC/P0_*`、`APP_IMU_BIAS_EST_DISABLE`、`APP_IMU_DT_MAX_S`、`APP_IMU_TEMP_LPF_ALPHA`、`APP_IMU_GYRO_GATE` | 独立 IMU 姿态 | 2 |
| 底盘 ESKF | `APP_CHASSIS_ESKF_Q_*`、`R_*`、`P0_*`、`SLIP_*`、`CONF_*`、`ACC_*`、`APP_CHASSIS_CONTROL_OBS_SOURCE` | 控制反馈 | 2 |
| 舵向驱动/三级环 | `APP_STEER_LPF_RC`、`CURRENT_LPF_RC`、`SPEED_MA_ENABLE`、`DT_MAX_S`、`STALE_GAP_S`、`VOFA_ENABLE`、`ANGLE_*`、`SPEED_*`、`CURRENT_*`、`VOLT_MAX`、`REV_HYST_RAD` | 舵向执行 | 4 |
| 舵向调试激励 | `APP_STEER_TEST_ENABLE/SQUARE/AMP_RAD/FREQ_HZ/ZERO_WHEEL_TORQUE` | 舵向测试目标/轮向 0 力矩 | 4.1/4.2 |
| 舵向预测（`舵向rls`） | `APP_STEER_PREDICT_ENABLE/DELAY_S/ACCEL_*/IN_CONTROL` | 力分配预测舵角 | 4.4 |
| 力控前馈 | `APP_CHASSIS_FF_ACC_LPF_RC/ACC_MAX`、`FF_ALPHA_*`、`SLOPE_LPF_RC`、`SLOPE_ACC_GATE` | 质量/坡度/惯量前馈 | 5.2 |
| 力控闭环 | `APP_CHASSIS_VXY_KP/KI/I_LIMIT/KD`、`W_KP/KI/I_LIMIT/KD`、`VXY_DEADBAND`、`VXY_OUT_LPF_RC`、`W_OUT_LPF_RC`、`W_PID_DEADBAND`、`YAW_ANGLE_*`、`GYRO_W`、`WHEEL_SPEED_LIMIT_SCALE`、`GYRO_W_MAX`、`FVXY_MAX`、`MZ_MAX`、`YAW_FB_TIMEOUT_US` | W=(Fx,Fy,Mz) | 5.3~5.6 |
| 功率/舵向 RLS | `APP_RLS_UPDATE_PERIOD_S`、`APP_RLS_POWER_*`、`APP_RLS_STEER_*`、`APP_RLS_*_SCALE/INIT` | RLS/VOFA 观测 | 6~8 |
| 整车惯量/逐频辨识 | `APP_CHASSIS_YAW_INERTIA`、`APP_CHASSIS_JZ_ID_ENABLE` | 惯量前馈/逐频 Jz | 9 |
| 分配/SOCP 开关 | `CHASSIS_ALLOCATOR_*`、`APP_CHASSIS_ALLOC_*`、`APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N` | 分配/SOCP | 9 |
| 零值项/保护 | `APP_CHASSIS_VXY_KD`、`W_KD`、`W_PID_DEADBAND`、`YAW_ANGLE_PID_DEADBAND` | PID/诊断 | 5 |

> 参数表里的 `APP_CHASSIS_*` 数值修改后，记得同步更新 `parameter_source_table.md/.csv` 的当前值与来源（新增/改名必须更新）。

### 1.4 脚本清单（先知道每个脚本吃什么数据）

| 任务 | 数据 | 脚本 | 说明 |
|---|---|---|---|
| IMU 零偏/温漂 | IMU 标定块 CSV | `BetaRobot/lib/lib_imu_preproc/tools/bmi088_calib.py` | 输入传感器系 gyro/温度/生效零偏 |
| IMU 安装角（roll/pitch） | IMU 标定块 CSV | `BetaRobot/lib/lib_imu_preproc/tools/bmi088_mount_calib.py` | yaw 不可观，沿用机械/当前矩阵 |
| IMU 杆臂 | 25ch 杆臂帧或 OBSERVER 帧 | `data/1/analysis/lever_arm_fit.py` | 旧脚本按旧 25ch 布局写死，需改通道/数据路径 |
| ESKF/观测器 | OBSERVER 帧 | `appdrvlib/tools/analyze_chassis_eskf.py` | 输出 report.md + 图 |
| 姿态动态对比 | OBSERVER 帧 | `appdrvlib/tools/analyze_chassis_attitude.py` | 陀螺积分参考对比 roll/pitch |
| 功率 RLS | RLS 帧 | `data/4/analyze_power_rls.py` | 当前脚本默认读同目录 `vofa+.csv` |
| 三路 RLS 综合分析 | RLS 帧 | `data/4/analyze_rls.py` | 假设三路计数/valid 一致；单路测试需改脚本 |
| 力控/yaw 诊断 | CONTROL 帧 | 暂无通用脚本 | 可参考 `data/3/analysis_after_force_limit/analyze_yaw.py`（旧 64ch 布局） |
| 舵向三级 PID | STEER 帧 | `appdrvlib/tools/analyze_chassis_steer.py` | 4 舵三级环统计 + 图；支持 `--only-test` |
| 运动学/分配主机自检 | 无需日志 | `BetaRobot/lib/lib_chassis/tools/verify_kinematics.py`、`lib/tools/test_chassis_torque_alloc.sh`、`test_chassis_eskf.sh` | 换车后先跑 |

**脚本缺口（后续新车建议优先补）**

1. 当前 CONTROL 帧的通用分析脚本（vx/vy 矢量误差、修正力方向、w/yaw 环、饱和率、分配结果）。
2. 单路 RLS（只开功率或只开舵向）的清洗/分析脚本；现有 `analyze_rls.py` 的三路计数一致性条件不适用。
3. `analyze_chassis_steer.py` 目前只做统计/时域图；自动阶跃指标（上升时间/超调）可后续补。

### 1.5 数据保存规范

建议每个批次：

```text
data/<YYYYMMDD>_<测试名>/
  README.md            # 日期、commit、参数、工况、电池电压、场地、测试人
  vofa+.csv            # 原始 VOFA+ JustFloat CSV
  analysis/            # 脚本输出、report.md、图
```

- **一次只改一类参数**；不要同时改 IMU 噪声和力控 PID。
- 每次记录：固件 commit、`APP_CHASSIS_VOFA_FRAME_SELECT`、RLS 开关、关键参数值、轮胎/地面、负载、电池电压。
- 调参前后的参数都要落盘，方便回滚。
- 不要把 `data/4/vofa+.csv` 这种历史文件覆盖成新数据；要新建批次目录。

### 1.6 蜂鸣器与额外功率

`app/app.c` 中的 `ChassisStatusBuzzerPoll` 在 1 ms daemon 任务内统一播放两种音效。开机、普通使能、失能和关闭额外功率均无独立提示音。

| 事件 | 音效 | 触发条件 |
|---|---|---|
| 模块离线 | `MUSIC_EFFECT_SHORT`，单声短鸣 | 启动后先留 1 s 等待反馈。任一路离线后每秒响一次，多路共用同一节拍，全部恢复后不再触发 |
| 开启额外功率 | `MUSIC_EFFECT_OK`，上行双音 | 每次进入额外功率档播放一次。若掉线音正在播放，等待它结束后在额外功率仍开启时播放 |

`AppChassisGetDeviceOnlineMask` 的 bit0–3、4–7 分别对应四轮向和四舵向，顺序均为 LF/LB/RB/RF。bit8–11 依次为 BMI088、云台通信、超级电容和云台 yaw DM4310。yaw 以 100 ms 反馈新鲜度判断，其余使用各自的 daemon 超时。

云台在 `DRIVE_BOOST` 档设置 `mode_boost` 的 bit3。正常运行时，底盘读取该位切换 SOCP 功率上限。STOP、云台失联、yaw 反馈失效、非法模式和惯量辨识均不启用额外功率。

| 档位 | 超电 CAN 裁判输入预算 | 额外负载预算 | 预留 | SOCP 上限 |
|---|---:|---:|---:|---:|
| 普通 | 75 W | 0 W | 5 W | 70 W |
| 额外功率 | 75 W | 100 W | 5 W | 170 W |

SOCP_CHECK 帧用 CH30 核对当拍预算，CH31 是模型功率，CH42 是超电反馈的负载功率。实测功率需检查 CH65 bit14，额外功率能否持续提供还取决于超电储能和硬件保护。

---

## 2. 阶段 1：测量（先做，10~30 分钟）

### 2.1 需要测什么

| 参数 | 用途 | 怎么测 |
|---|---|---|
| `APP_CHASSIS_MASS_LF/LB/RB/RF` | 质量前馈、法向支持力、`APP_CHASSIS_MASS_ALL`、RLS 初值 | 四轮静态载荷 |
| `APP_CHASSIS_MASS_ALL` | 自动求和 | 四个质量相加，核对总质量 |
| `CHASSIS_HALF_LEN/WIDTH`、`CHASSIS_WHEEL_RADIUS` | 逆解/正解、轮缘力矩换算 | 机械图纸/卡尺；换车必须复核 |
| `APP_WHEEL_GEAR_RATIO`、`APP_WHEEL_TORQUE_CONSTANT` | 轮向力矩 ↔ 电流、功率 RLS、Jz 逐频辨识 | 手册/实物；先用手册值，不改再谈辨识 |
| `CHASSIS_CG_HEIGHT` | 质心高度（用于载荷转移） | 机械量或四秤倾斜法；没有条件就保留名义值并标 TODO |

### 2.2 四轮静态载荷

1. 车摆平，轮胎气压/地面一致，电机不通电或使能但不出力。
2. 四台秤分别垫在四个轮下，读 `LF/LB/RB/RF` 的**质量读数 kg**；只有一台秤时用刚性板轮换，但必须保持车身水平、垫块高度一致。
3. 填 `APP_CHASSIS_MASS_LF...RF`，确认 `APP_CHASSIS_MASS_ALL` 等于四轮之和，且接近整车实际质量。
4. 如果总质量与 CAD/历史值差异大，先查机械/电池/配重，不要用 PID 去补。

> `APP_CHASSIS_MASS_*` 在代码里用于 `Fn_static = m_i·g` 和质量前馈，单位是 **kg**，不是 N。秤读数是 kg 就直接填；如果是 N，先除以 `APP_CHASSIS_GRAVITY`。

### 2.3 通过标准

- 四轮质量之和与整车质量一致（建议 ≤1% 误差）。
- 四轮载荷分布与机械结构一致；如果某轮明显异常，查装配/线缆/轮子卡滞。
- 更新参数后重新编译通过；`APP_CHASSIS_MASS_ALL` 由宏自动求和，不要手写总质量。

---

## 3. 阶段 2：IMU 辨识与 ESKF/观测器调参

**目标**：让控制用的 `vx/vy/w/pitch/roll` 可信。当前控制源是 `FUSED`，所以 `APP_IMU_*` 和 `APP_CHASSIS_ESKF_*` 两组参数都会影响控制反馈；不要只调其中一组。

### 3.1 IMU 零偏 / 温度系数（辨识）

参数：`CHASSIS_IMU_GYRO_BIAS_X/Y/Z`、`CHASSIS_IMU_GYRO_BIAS_TEMPCO_X/Y/Z`、`CHASSIS_IMU_TEMP_REF_C`。

**采集设置（临时）**

1. `app_parameter.h`：
   - `APP_IMU_VOFA_ENABLE = 1u`
   - `APP_IMU_VOFA_BASE_CH = 68u`
2. `app/app_vofa_cfg.h`：
   - `VOFA_CHANNELS = 86u`（覆盖 CH1..CH86；CH68..CH86 为 19 通道 IMU 块）
   - 当前单任务 500Hz，`APP_CHASSIS_VOFA_SEND_DIV=4` 对应 SOCP_CHECK 125Hz，其他帧仍为 250Hz
3. `APP_CHASSIS_VOFA_FRAME_SELECT` 选 `OBSERVER` 或 `CONTROL`（**不要选 RLS**）。
4. 重新编译烧录，车静止、电机不输出，录制 5 分钟（只标零偏）或 30~60 分钟自热（想拟合温漂，温差需 >3℃）。

**运行脚本**（示例，路径按批次改）：

```bash
python3 betarobot_all_rudder_chassis/BetaRobot/lib/lib_imu_preproc/tools/bmi088_calib.py \
  data/<批次>/imu_static.csv --base 68 --skip 20 --tail 60
```

- 脚本输出可直接粘贴到 `robot_def.h` 的零偏/温漂/参考温度。
- `APP_IMU_BIAS_EST_DISABLE` 当前为 `1`（用离线标定、冻结在线零偏估计）。先保持这个策略；在线估计是后续算法选项，不要把两套零偏同时放开。
- 如果温度跨度 <3℃，脚本会放弃温漂拟合，只给当前温度下的零偏；这时不要把 `TEMPCO` 留成“拟合失败但非零”的值。

### 3.2 IMU 安装矩阵（SW 项，但要验证）

参数：`CHASSIS_IMU_X_AXIS_*`、`CHASSIS_IMU_Y_AXIS_*`、`CHASSIS_IMU_Z_AXIS_*`。

```bash
python3 betarobot_all_rudder_chassis/BetaRobot/lib/lib_imu_preproc/tools/bmi088_mount_calib.py \
  data/<批次>/imu_static.csv --base 68 --skip 5
```

- 脚本只用静态重力方向辨识 **roll/pitch**；绕竖直轴的 yaw 不可观，不能靠这个脚本确定安装 yaw。
- 如果安装矩阵被改过，先用机械基准/已知朝向核对 yaw，再用脚本核对 roll/pitch。
- 完成后把 IMU 标定块关掉（`APP_IMU_VOFA_ENABLE=0`、`BASE_CH` 和 `VOFA_CHANNELS` 恢复），避免影响正常 VOFA 帧。

### 3.3 IMU 杆臂（SW 机械数据；z 暂 0）

参数：`CHASSIS_IMU_POS_X/Y/Z`。当前按 2026-12-18 SW 机械读数 (mm→m)：`x=+0.049623, y=+0.133199, z=0`；z=0 是暂定值（旧拟合 z≈0.093m）。

**激励/说明**：车在平地上原地自转（`w` 命令正/反各一段，建议 10~20 s，角速度覆盖约 ±2~4 rad/s），轮胎不能打滑；不要同时大幅平动。`data/1` 的经验是纯偏航转动对 x/y 约束好，z 约束弱；当前 z=0 只是暂定收尾，后续最好量一下 IMU 相对底盘系原点 O 的高度。

**数据/脚本**：`data/1/analysis/lever_arm_fit.py` 是当前杆臂拟合算法参考，但它按旧 25ch 帧写死通道。当前固件可以用两种方式：

1. 临时让 `AppChassisRun` 调 `ChassisVofaImuMountCalibSend`（25ch：CH1~3 机体系 acc、CH4~6 gyro、CH7~9 euler、CH10~12 轮速正解 vx/vy/w、CH13 valid、CH14 force_block、CH15 theta valid），录完再切回。
2. 用 `OBSERVER` 帧，把 `lever_arm_fit.py` 的通道映射改成：
   - acc：CH61~63（`imu_acc`）
   - gyro：CH58~60（`imu_gyro`）
   - fwd vx/vy/w：CH15~17
   - 姿态/euler：CH11~13 或 CH1~3（按脚本用的参考系选）

**通过标准**：x/y 已按 SW 机械数据，正反转动拟合仅作为校验；z=0 时注意 roll/pitch 动态下会有高度误差，后续有实测再补。若轮速/陀螺尺度差（data/6 约 9%）还没解决，先做 3.4。

### 3.4 陀螺/轮速尺度一致性（当前已知风险）

`data/1` 记录显示：IMU 陀螺 z 与轮速正解 w 的比值稳定在约 **1.07**（轮速 w 低约 6.6%）。在调 `w` 环和速度环前，先做一次原地自转：

- 数据：`OBSERVER` 帧，看 ESKF w（CH4）、独立 IMU w（CH14）、轮速正解 w（CH17）。
- 判定：如果比例在两个方向、不同速度段都稳定偏高，说明是**几何/传动/陀螺尺度**问题，不是打滑；不要靠 `w` PID 积分硬补。
- 排查顺序：轮半径/减速比（SW）→ 轮胎有效滚动半径 → IMU 安装/陀螺尺度。当前固件没有单独的陀螺 z 尺度宏；如果确认是陀螺尺度，后续需要加尺度参数或更换标定方法，不能直接改轮半径来“凑”。
- 主机自检可先用 `test_chassis_eskf.sh` 的轮速尺度参数复现：

```bash
./betarobot_all_rudder_chassis/appdrvlib/tools/test_chassis_eskf.sh /tmp/sim_scale 0.934
```

### 3.5 ESKF/观测器噪声与门控调参

两组参数不要混：

- `APP_IMU_*`：独立 BMI088 6 状态 IMU ESKF（姿态/陀螺）。
- `APP_CHASSIS_ESKF_*`：6+n 融合 ESKF（控制反馈 `control_*`、滑移置信度、加速度）。

**先保持默认，做两类数据**：

1. **静态**：静止 5 分钟，检查 roll/pitch 收敛、yaw 漂移、`|acc|`、conf、`r_tilt`/gate。
2. **动态**：低速直行、左右转、原地旋转、加减速，检查 `vx/vy/w`、conf、`acc_filt`、innovation 是否发散。

**脚本**：

```bash
python3 betarobot_all_rudder_chassis/appdrvlib/tools/analyze_chassis_eskf.py \
  data/<批次>/observer.csv --mass <实测总质量kg> --out data/<批次>/analysis_eskf

python3 betarobot_all_rudder_chassis/appdrvlib/tools/analyze_chassis_attitude.py \
  data/<批次>/observer.csv --out data/<批次>/analysis_att
```

**调参顺序**：

1. 先确认 `control_att_valid/control_vel_valid` 稳定为 1，低置信事件不频繁。
2. 调 `APP_CHASSIS_ESKF_R_*`/`Q_*`/`P0_*`：静态信 IMU、动态信轮速；先让静态不飘、动态不滞后，再谈噪声。
3. 调 `APP_CHASSIS_ESKF_SLIP_*`/`CONF_*`：只在明显打滑/冲击工况看；不要为了“看起来平滑”把置信度压低到正常行驶也掉。
4. `APP_CHASSIS_ESKF_ACC_SCALE`：静态下比较预处理 acc 模长与 g；若明显偏离，改 scale 后再复测杆臂和运动加速度。
5. `APP_CHASSIS_ESKF_ACC_GATE_ON/OFF`、`ACC_LPF_RC`：影响姿态门控和运动加速度滤波；先保证静态和稳态不误门控，再调阈值。
6. `APP_CHASSIS_CONTROL_OBS_SOURCE`：默认 `FUSED`；只有在 OBSERVER 帧里确认两套观测都合理、且需要对比时才临时切 `INDEPENDENT`，调完切回。

> 注意：`APP_IMU_GYRO_GATE`、`APP_IMU_BIAS_EST_DISABLE`、`APP_IMU_Q_*`、`APP_IMU_R_ACC` 主要影响独立 IMU ESKF/姿态；`APP_CHASSIS_ESKF_*` 直接决定控制反馈。修改任何一组都要重新看 OBSERVER 帧。

### 3.6 通过标准

- 静态：态度收敛，yaw 漂移与零偏/温漂一致；`control_att_valid=1`。
- 动态：`vx/vy/w` 与轮速正解/陀螺的合理关系成立；轮速/陀螺尺度问题（data/6 约 9%）已定位或明确记录。
- `analyze_chassis_eskf.py` 的 report.md：没有持续低置信、没有发散、RMS 与历史数据同量级。
- 主机端仿真：`test_chassis_eskf.sh` 通过。

---

## 4. 阶段 3：运动学、舵零位、方向与分配自检

在给轮向力矩之前，先确认“几何/方向/分配”没有符号错误。

### 4.1 主机端自检（换车先跑）

```bash
cd betarobot_all_rudder_chassis
python3 BetaRobot/lib/lib_chassis/tools/verify_kinematics.py \
  --half-len 0.1535 --half-width 0.1535 --radius 0.05025
./lib/tools/test_chassis_torque_alloc.sh
./appdrvlib/tools/test_chassis_eskf.sh /tmp/chassis_eskf_sim
```

- `verify_kinematics.py`：逆解/正解往返、力分配 $J^Tf=W$、最小范数性；换车要传新几何。
- `test_chassis_torque_alloc.sh`：新 SOCP 分配器的主机自检（三级字典序、摩擦圆、轮端力矩、功率、优先级、退化/随机工况）；测试里几何是写死的，换车要改测试几何。
- `test_chassis_eskf.sh`：观测器主机仿真；可用第二个参数模拟轮速尺度。
- 这些通过后再上车，否则上车后很难区分“控制问题”还是“模型/符号问题”。

### 4.2 舵零位/方向/符号（标定零点 + Live Watch）

1. 架空，确认 4 个舵轮机械零位；按 `robot_def.h` 的 `MOTOR_STEER_*_OFFSET/DIR` 和 `MOTOR_WHEEL_*_DIR` 核对。
2. 用 Live Watch 看：
   - `g_steer_target_motor[4]`、`g_steer_joint_rad[4]`
   - `g_steer_angle_out/speed_out/current_out/volt_cmd`
   - `g_steer_current[4]`、`g_steer_speed[4]`
   - `g_chassis_theta`、`g_chassis_theta_valid`
3. 给小的 `vx/vy/w` 命令，确认：
   - 4 个舵角目标与车体系方向一致；
   - `theta` 正方向为“云台在底盘逆时针方向”；
   - `w` 正方向为俯视逆时针；
   - 轮向力矩/电机方向在架空时与指令一致；
   - `force_block=0`、`cmd_valid=1`、`alloc_ok=1`。
4. 检查云台链路/daemon 和 yaw DM4310 反馈新鲜度：`theta_valid=0` 或链路掉线会进入 `force_block`（bit0/bit1），`APP_CHASSIS_YAW_FB_TIMEOUT_US` 当前 100 ms；不要把“力控突然没输出”误判成 PID 问题。
5. 如果 `theta` 或 `vx/vy` 符号反了，先修符号/安装/零位，不要用 PID 反号去盖。

---

## 5. 阶段 4：舵向三级 PID（调参）

### 5.1 舵向调试帧与宏开关

当前已经增加舵向专用 VOFA 帧：

- `app_parameter.h`：调舵向时把 `APP_CHASSIS_VOFA_FRAME_SELECT` 设为 `APP_CHASSIS_VOFA_FRAME_STEER`（当前临时为 TASK，采完切回 OBSERVER/CONTROL/STEER）；
- 67 通道帧，4 舵各 12 通道，外加公共状态；完整映射见 `app_chassis.c` 的 `ChassisVofaSteerSend` 头注释；
- 分析脚本：`appdrvlib/tools/analyze_chassis_steer.py`，可输出每舵误差 RMS/最大值、输出最大值和图。

舵向激励由宏控制：

```c
#define APP_STEER_TEST_ENABLE 0u          // 调试时置 1；当前调完关闭
#define APP_STEER_TEST_SQUARE 1u          // 0 = 正弦，1 = 方波（阶跃响应用）
#define APP_STEER_TEST_AMP_RAD DEG_TO_RAD(60.0f) // 舵轮侧幅值；当前 data/5 用 60°
#define APP_STEER_TEST_FREQ_HZ 0.25f      // 频率
#define APP_STEER_TEST_ZERO_WHEEL_TORQUE 1u // 测试期间轮向 0 力矩
```

- `ENABLE=1` 且底盘使能（comm 在线 + θ 有效 + 非 STOP）后，4 个舵的目标被统一测试目标覆盖；失能/关闭时恢复逆解目标。
- `SQUARE=1` 做 ±A 方波，适合看阶跃超调/振荡；`SQUARE=0` 做正弦，适合看相位/带宽。
- 测试目标限制在 ±90°，不会主动进入 ±180° 反向分支；`CH56` 是反向掩码，出现翻转要检查。
- `ZERO_WHEEL_TORQUE=1` 时测试期间力控轮向输出强制 0，避免轮子同时驱动；调完把 `ENABLE` 置 0。
- 如果 `ENABLE=0`，仍可用 STEER 帧观察正常逆解/手动 `vx/vy` 激励下的舵向响应。

> 旧的 `BetaRobot/lib/lib_chassis/tools/analyze_vofa_rudder.py`、`analyze_force_alloc.py` 是半舵/旧 27~29ch 布局，**不能直接用于当前全舵 67ch 帧**。

### 5.2 测试流程

1. 抬轮，确认 4 个舵能自由转动，周围无障碍物。
2. 设 `APP_CHASSIS_VOFA_FRAME_SELECT=STEER`、`APP_STEER_TEST_ENABLE=1`；按需选择 `SQUARE`、幅值、频率；只调舵向时建议 `ZERO_WHEEL_TORQUE=1`，地面带载测试按需要设为 0。
3. 底盘使能后录制 10~30 s；用 VOFA+ 直接看曲线，或运行：

```bash
python3 betarobot_all_rudder_chassis/appdrvlib/tools/analyze_chassis_steer.py \
  data/<批次>/steer.csv --out data/<批次>/steer_analysis --only-test
```

4. 先看 4 个舵的 `target_rad/actual_joint` 跟踪，再看 `angle_err → angle_out → speed → speed_out → current → current_out/volt_cmd` 哪一级先饱和/振荡。
5. **不要**在测试期间同时调力控；`ZERO_WHEEL_TORQUE=1` 时轮向已经不输出，正好隔离。
6. 如果不用自动激励，也可以保持 `ENABLE=0`，用很小的 `vx/vy` 方向切换产生舵角目标阶跃；但无法保证 4 舵同目标、也无法控制阶跃幅值，PID 对比不如自动激励干净。
7. 调完：`APP_STEER_TEST_ENABLE=0`，恢复 `APP_CHASSIS_VOFA_FRAME_SELECT` 到需要的帧。

### 5.3 调参顺序：电流 → 速度 → 角度

| 环 | 参数 | 观察 | 方法 |
|---|---|---|---|
| 电流（最内） | `APP_STEER_CURRENT_KP/KI/KD`、`APP_STEER_CURRENT_I_LIMIT`、`APP_STEER_VOLT_MAX` | `g_steer_current` vs `g_steer_current_out`、`g_steer_volt_cmd` | 小角度阶跃；先确认符号、无饱和/振荡；电流环输出是电压 V；`APP_STEER_CURRENT_MAX` 是速度环电流给定限幅 |
| 速度（中间） | `APP_STEER_SPEED_KP/KI/KD`、`APP_STEER_SPEED_I_LIMIT`、`APP_STEER_SPEED_MAX` | `g_steer_speed`、`g_steer_speed_err`、`g_steer_speed_out` | 电流环稳定后调；小角度阶跃看速度跟踪；积分限幅先小于电流上限 |
| 角度（最外） | `APP_STEER_ANGLE_KP/KI/KD`、`APP_STEER_ANGLE_D_LPF_RC`、`APP_STEER_ANGLE_I_LIMIT` | `g_steer_joint_rad` vs target、`g_steer_angle_err`、`g_steer_angle_out` | 速度环稳定后调；位置环当前 `KI=0`，先只用 P+D；D 是测量微分 |
| 滤波/保护 | `APP_STEER_LPF_RC`、`APP_STEER_CURRENT_LPF_RC`、`APP_STEER_SPEED_MA_ENABLE`、`APP_STEER_DT_MAX_S`、`APP_STEER_STALE_GAP_S` | 噪声/滞后/丢帧 | 最后再动；`DT_MAX_STALE_GAP` 是安全门限，不要为了让曲线好看而放大 |
| ±180° 回切 | `APP_STEER_REV_HYST_RAD` | 换向点是否抖动 | 出现反向解在临界角附近来回切时再调 |
| 预测（不是三级 PID） | `APP_STEER_PREDICT_*` | 预测舵角 vs 实际 | 见 6.4；当前 `IN_CONTROL` 只用匀速预测，加速度模型只观测 |

**方法建议**：

- 先给小阶跃（舵角约 0.1~0.3 rad），看 4 个舵是否一致；再增大到实际工作幅值。
- 先加 P，不加 I；有稳态误差再加 I，但积分限幅要低于实际限幅。出现持续振荡先降 P/加滤波/查反馈延迟，不要继续加 I。
- 速度环 `APP_STEER_SPEED_MAX` 是角环输出限幅；`APP_STEER_CURRENT_MAX` 是速度环输出限幅；`APP_STEER_VOLT_MAX` 是电流环输出限幅。三层限幅要逐级匹配，避免内环先饱和。
- 4 个舵共用一套参数；如果某个舵明显慢/响，先查机械/电流/零位，而不是给四路不同 PID（当前代码也是共用）。

> **当前 data/5 地面 60° 方波测试后的结果**：第一轮位置环 KP 12、KD 0.4；速度环 KP 0.6；电流环 KP 6 / KI 200；第二轮将位置环 KP 提到 14、速度限幅 8→10、电流限幅 2→2.5。第二轮地面/离地验证见 [data/5/steering_pid_analysis_round3.md](../../data/5/steering_pid_analysis_round3.md)：离地尾段无持续振荡，但电压/速度已接近 18 V / 10 rad/s 限幅。测试数据与模型见 [data/5/steering_pid_analysis.md](../../data/5/steering_pid_analysis.md) 与 [data/5/steering_pid_analysis_round2.md](../../data/5/steering_pid_analysis_round2.md)。

### 5.4 舵向预测参数（`舵向rls` 组）

6 个宏：`APP_STEER_PREDICT_ENABLE`、`DELAY_S`、`ACCEL_ENABLE`、`ACCEL_LPF_TAU_S`、`ACCEL_GAIN`、`IN_CONTROL`。

- 当前 `APP_STEER_PREDICT_IN_CONTROL=1` 时，力分配用的是 **匀速预测** `θ + ω_raw·DELAY_S`；`ACCEL_GAIN` 只影响 `g_steer_pred_ca_rad`（观测/诊断），不影响控制。先调 `DELAY_S`，不要先把时间花在 `ACCEL_GAIN`。
- `DELAY_S` 应该覆盖 GM6020 反馈帧年龄 + 控制计算 + 舵向 CAN + 轮向 CAN/电流生效延迟；`data/1` 的 4 ms 只是初值，需用当前车的数据重拟合。
- 数据：舵角指令/实际/速度、时间戳；旧的 `data/1/analysis/chassis_2026-12-15_pred/analyze_steer_prediction.py` 是旧 52ch 帧，只作算法参考，需按当前帧改通道。
- 评价：比较预测角与未来实际角在不同 `DELAY_S` 下的误差；`±180°` 分支处要排除或单独处理。

**通过标准**：4 舵无持续振荡、无饱和；角度跟踪误差在可接受范围；当前预测延迟下，力分配不会因舵角滞后产生明显横向分量。

---

## 6. 阶段 5：力控调参

### 6.1 当前力控结构（理解后再调）

当前代码（`appdrvlib_chassis_force_ctrl`）：

```text
vx/vy 速度误差矢量 e = (vx_cmd - vx_fb, vy_cmd - vy_fb)
|F_corr| = PID_vxy(|e|)
F_corr = |F_corr| · e / |e|
W_xy = F_ff + F_corr
W_mz = PID_w(w_cmd, w_fb, ff_mz)
```

- **vx/vy 不是两个独立 PID**，不要按 x/y 各自调；调的是误差模长 PID 和方向。
- 前馈在 PID 外叠加；修正力方向与速度误差方向一致。
- 普通模式默认 `CHASSIS_ALLOCATOR_OUTPUT_SELECT=CHASSIS_ALLOCATOR_OUTPUT_SOCP`，500 Hz 更新 W、分配和下发。惯量辨识保持原最小范数输出。
- 当前 CONTROL 帧没有 vx/vy 模长 PID 的 `vel_err_mag`/`force_corr_mag` 通道；可用 CH4~9 算误差、CH1~2 减 CH58~59 算修正力，或 Live Watch 看 `s_chassis_force_ctrl.data`。

#### 6.1.1 速度指令与闭环输出限幅

普通模式每 2 ms 用限速后的摇杆目标与 ESKF 速度做闭环。平动指令模长限于额定轮端线速。横摆目标上限根据最近一次有效平动反馈按 `max(0, 0.7 V − ‖v_fb‖) / r` 计算。平动松杆时速度给定当拍归零，速度环按实际速度误差制动。车辆仍需制动距离。STOP 则直接切断轮向驱动力。

| `app_parameter.h` 参数 | 标称上限 | 作用 |
|---|---:|---|
| `APP_CHASSIS_FVXY_MAX` | 502 N | 平动修正力与水平合力的模长上限 |
| `APP_CHASSIS_MZ_MAX` | ±109 N·m | 横摆力矩输出范围 |

平动 PID 的修正力和叠加前馈后的合力都按模长限幅。横摆速率 PID 对含前馈的力矩限幅。PID 在自身输出饱和且积分继续推高输出时停止本拍积分。平动合力限幅及 SOCP 因附着、轮端力矩或功率约束产生的降额均不反馈给积分器。

SOCP_CHECK 帧中，CH34–35 是平动目标，CH37–38 是实际反馈。松杆后先确认目标归零，再看 CH1–2 的合力是否沿制动方向。CH3 为期望横摆力矩，CH24–25 为 SOCP 分配比例。

### 6.2 前馈参数（先做）

参数：`APP_CHASSIS_FF_ACC_LPF_RC`、`FF_ACC_MAX`、`FF_ALPHA_LPF_RC`、`FF_ALPHA_MAX`、`SLOPE_LPF_RC`、`SLOPE_ACC_GATE`；质量/坡度和惯量项由 `APP_CHASSIS_MASS_*`、`robot_def.h` 的 `APP_CHASSIS_YAW_INERTIA` 提供。整车广义摩擦前馈和摩擦模型参数均已删除。

**先确认符号和模型，再调滤波器**：

1. 平地上静止：前馈应接近 0（除坡度滤波残差）；看 CONTROL 帧 CH58~60 和 `ax_cmd/ay_cmd`。
2. 小坡/垫高：抬头为正，`pitch>0` 时 `Fx_ff` 应为正（补偿重力），`roll>0` 时 `Fy_ff` 方向按代码 `+m g sin(roll)` 检查；符号反了先改安装/符号，不要加 PID。
3. 指令加速度/角加速度：用缓慢加减速、旋转指令，看 `ff_fx/ff_fy/ff_mz` 是否跟随、是否被 `FF_ACC_MAX`/`FF_ALPHA_MAX` 削顶。
4. 滤波器：`FF_*_LPF_RC` 太小会抖/打电流，太大则前馈滞后；在指令阶跃/斜坡下比较 `ff` 与需求。`SLOPE_ACC_GATE` 是冻结坡度更新的加速度门限，静止/准静态才更新坡度。
5. 惯量前馈使用 `APP_CHASSIS_YAW_INERTIA=0.93f`。按第 9 节重新辨识并修改参数后，复测横摆力控。

### 6.3 w 内环（先调）

**隔离**：`vx/vy=0`，把 yaw 角度外环临时关掉（`APP_CHASSIS_YAW_ANGLE_KP/KI/KD=0`），用 NORMAL 模式下的云台 w 前馈给阶跃；或者用 GYRO 模式把 `APP_CHASSIS_GYRO_W` 设成小目标（需改宏重烧）。前者更适合做连续阶跃。

**参数**：`APP_CHASSIS_W_KP/KI/I_LIMIT`、`APP_CHASSIS_W_OUT_LPF_RC`、`APP_CHASSIS_W_PID_DEADBAND`（应为 0）。

**数据**：CONTROL 帧 CH6/CH9（w_cmd/w_fb）、CH1~3（W）、CH61~62（w PID P/I）；`data/3/analysis_after_force_limit/analyze_yaw.py` 可以作模板（旧 64ch 布局，当前帧前 64 通道基本兼容；它里面的身份检查写死了旧 KP=2/20，改增益后要同步改脚本常数）。

**方法**：从小 w 阶跃（如 0.3~1 rad/s）开始，先 P 后 I；看响应是否过冲、是否持续振荡、是否达到横摆力矩限幅；w 环稳定后再恢复 yaw 角度外环。

### 6.4 yaw 角度外环

**隔离**：NORMAL/HOLE 模式，`vx/vy=0`，w 内环已稳定；通过旋转/转动云台产生 `theta` 阶跃（例如 ±0.2~0.5 rad）。

**参数**：`APP_CHASSIS_YAW_ANGLE_KP/KI/KD`、`APP_CHASSIS_YAW_ANGLE_I_LIMIT`、`APP_CHASSIS_YAW_ANGLE_OUT_MAX`、`APP_CHASSIS_YAW_ANGLE_DEADZONE`。当前外环 `KI=0`、`KD=0`，先 P；死区 2°，按需求调整。`w_cmd = PID_angle + w_ff`，注意 theta 正方向与底盘正转关系。

**数据**：CH10 yaw_err、CH11 yaw_corr、CH12 w_ff、CH6 w_cmd、CH9 w_fb、CH3 Mz、CH63~64 yaw PID P/I。

**通过标准**：theta 阶跃后能对齐、无持续振荡；yaw_err 稳态在死区内；w_cmd 不顶 5 rad/s；Mz 不长期顶 MZ_MAX。

### 6.5 vx/vy 矢量速度环

**隔离**：`FREE` 模式（不跟随云台、`w_cmd=0`），只给 `vx/vy`；先低速小阶跃，再逐步幅值。不要用 NORMAL 模式调 vx/vy，否则 yaw 角度外环会同时动。

**参数**：`APP_CHASSIS_VXY_KP/KI/I_LIMIT`、`APP_CHASSIS_VXY_DEADBAND`、`APP_CHASSIS_VXY_OUT_LPF_RC`、`APP_CHASSIS_VXY_KD`（当前 0）、`APP_CHASSIS_FVXY_MAX`。

**方法**：

1. 分别给 +x、-x、+y、-y、斜向阶跃/斜坡，检查速度误差模长、修正力方向与误差方向一致（点积 >0）、无持续振荡。
2. 先 P 后 I；观察 W 是否长时间顶 `FVXY_MAX`；若顶限幅，先降命令或查摩擦/舵角/前馈，不要继续加增益。
3. `VXY_DEADBAND` 作用在误差模长上（当前 0.02 m/s）；如果稳态总差 0.02 m/s，确认是死区而不是积分不足。
4. 方向性检查：相同幅值的 +x 与 +y 响应应接近；如果明显不对称，查舵角/分配/轮向方向/机械阻力，而不是给 x/y 单独调参。
5. 通过后再做“阶跃 + 旋转”复合工况，确认 yaw 与平动耦合可接受。

### 6.6 限幅与回归

- `APP_CHASSIS_FVXY_MAX`、`APP_CHASSIS_MZ_MAX`：当前 502 N / 109 N·m 是理论电机能力；首次调参建议用较低指令幅值，不要靠改大限幅来解决响应慢。
- `APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N` 是新 SOCP 用单轮力上限（由 `M3508_MAX_CURRENT_A × APP_WHEEL_TORQUE_CONSTANT × APP_WHEEL_GEAR_RATIO / CHASSIS_WHEEL_RADIUS` 计算，约 125.5 N），不影响最小范数；换 Kt/半径/减速比/电流上限后自动跟随宏。
- 小陀螺目标为 10 rad/s。额定轮端线速约 3.033 m/s，横摆预算取 70%，角点半径约 0.21708 m，零平动时上限约 9.78 rad/s。平动和横摆的协调方式见 §6.1。
- 调完每个环都跑一次回归：低速直线、加减速、左右转、原地旋转、斜行；记录 CONTROL 帧和 CPU 占用（CH65~67）。

---

## 7. 阶段 6：功率 RLS（可以最早做，不阻塞控制）

### 7.1 模型和当前状态

```text
P_meas ≈ Kt_w·Σ(I·ω) + k1·Σ|ω| + k2·ΣI² + k3
```

- 只对 4 个轮向 M3508；舵向 GM6020 不在 `chassis_power_w` 里。
- 当前 `APP_RLS_POWER_UPDATE_ENABLE=1`，上电静止 1 s 自动标定 `k3_idle_w`；标定完成前不拟合。
- 当前 `Kt_w`、`k1`、`k2` 同时拟合，代码没有“固定 Kt”开关；如果出现共线，需要改代码/加开关，不能靠调 PID 解决。
- 功率 RLS 输出目前**不接控制**；它不改变电机输出，改的是 VOFA 观测和后续功率预测/限幅的基础。

### 7.2 采集步骤

1. `APP_RLS_POWER_UPDATE_ENABLE=1`，`APP_RLS_STEER_UPDATE_ENABLE=0`（一次只开一个更容易看）。
2. `APP_CHASSIS_VOFA_FRAME_SELECT=RLS`，烧录。
3. 上电后先**静止至少 1 s**，确认 RLS 帧 CH41 `cal_done=1`；如果一直是 0，看 CH42 `cal_count`，检查轮速/电流是否都低于 `APP_RLS_POWER_STATIC_CAL_*` 阈值。
4. 录制激励（建议 30~90 s）：
   - 静止 5 s（静态项确认）；
   - 直线低速 → 中速 → 高速，每个平台 5~10 s；
   - 直线加减速往返若干次；
   - 左右转向/斜行、原地旋转（让 4 轮都有不同转速/电流）；
   - 避免长时间怠速、避免轮胎打滑/撞限位、避免超出功率/温度。
5. 保存为 `data/<批次>/vofa+.csv`，复制脚本到同目录运行：

```bash
cd data/<批次>
# 把 VOFA+ 原始日志保存为 vofa+.csv（脚本按同目录 vofa+.csv 读取）
cp ../4/analyze_power_rls.py .
python3 analyze_power_rls.py
```

> `analyze_power_rls.py` 按 `ROOT/vofa+.csv` 读文件，并输出 `power_rls_clean.csv`。如果不想复制，也可以修改脚本的 `SRC` 路径。

### 7.3 看什么

- CH1~4 参数首帧/末帧、是否还在变化；CH26 更新计数；CH34~39 flags；CH40 原始功率；CH41 cal_done；CH44~48 预测/残差。
- 脚本输出：清洗后帧数、更新次数、MAE/RMSE/bias/R²、末帧 Kt/k1/k2。
- 典型问题：
  - `k2` 长期贴上限 → 先检查激励是否覆盖高电流段、模型是否缺项，再考虑调整 `APP_RLS_POWER_PARAM_MIN/MAX` 或启动基准；不要直接无限放宽。
  - `k3` 不是静止功率 → 检查上电静止标定条件。
  - `valid=1/frozen=0` 不等于参数可用；必须看收敛、残差、物理一致性。

### 7.4 参数怎么改

- `APP_RLS_POWER_KT_INIT_*`、`APP_RLS_POWER_K1_INIT_*`、`APP_RLS_POWER_K2_INIT_*`、`APP_RLS_POWER_K3_INIT_W`：启动初值和归一化尺度（当前功率的 `SCALE` 就是 `INIT` 别名）；改初值会同时改变归一化，必须一起更新。
- `APP_RLS_POWER_PARAM_MIN/MAX`：归一化参数限制（当前 0.8/1.2）；建议等收敛稳定后再放开，且记录理由。
- `APP_RLS_POWER_STATIC_CAL_*`：静态标定条件/时长/下限；上电必须静止。
- `APP_RLS_POWER_UPDATE_PERIOD_S`：当前 20 ms；CPU 紧张时可放慢，但需要重新评估收敛和数据量。
- `APP_RLS_POWER_PREDICT_ENABLE`：只控制 CH44~48 是否发预测，不影响拟合。

**通过标准**：参数在窗口内平稳、不长期贴边；20 ms 更新帧残差 R² 可接受；k3 合理；没有把 `chassis_power_w` 的传感器/单位问题算进 Kt。功率 RLS 目前只作为观测/后续功率控制基础，不要把它直接接到力矩限幅。

---

## 8. 阶段 7：舵向 RLS

### 8.1 模型

```text
Kt_s·I - bias = J·alpha + B·omega + Fc·sign(omega)
```

每个舵电机独立一组 `J/B/Fc`；`Kt_s` 当前用手册 `APP_STEER_TORQUE_CONSTANT=0.741`，bias 手动。当前 `APP_RLS_STEER_UPDATE_ENABLE=0`。

### 8.2 采集步骤

1. 先完成阶段 4 的舵向三环，确保舵角不振荡、电流不饱和。
2. **抬轮**，让舵轮脱离地面负载；地面轮胎回正力矩会污染 J/B/Fc。
3. 打开 `APP_RLS_STEER_UPDATE_ENABLE=1`，其他 RLS 关闭；`APP_CHASSIS_VOFA_FRAME_SELECT=RLS`。
4. 用低幅、平滑的方向扫描/正弦激励驱动 4 个舵（可通过 `vx/vy` 方向扫描，`w=0`，或专门舵向测试）。建议从约 0.2~0.3 Hz、0.2~0.4 rad 的方向正弦开始，逐步加大到电流/速度有足够激励但不饱和；每段 10 s 以上。避免：
   - `±180°` 连续翻转/阶跃（alpha 尖峰）；
   - 电流/电压饱和；
   - 长时间不动（无激励）或大幅抖动。
5. 录制 RLS 帧。当前没有“只分析舵向 RLS”的现成脚本：
   - 若三路 RLS 都开且计数/valid 一致，可用 `data/4/analyze_rls.py`；
   - 只开舵向时，`analyze_rls.py` 的“三路计数相等 + flags=1/1/15”条件不成立，需要复制 `analyze_power_rls.py` 的清洗思路或临时解析 CH14~25/CH30~33。
6. 看四路 `J/B/Fc` 是否接近（同一舵机/轮组），更新计数是否正常，参数是否贴边/仍在大幅变化。

### 8.3 结果怎么用

- 当前 `APP_STEER_PREDICT_*` 6 个宏只使用手动/离线参数；`J/B/Fc` 还没有对应的控制接口/宏。RLS 结果先用于评估、后续预测模型；不要认为打开 RLS 就会自动改善舵向预测。
- 如果要接入，先保证抬轮四路一致性，再落地小速度测试；地面负载下参数会系统性变化。

**通过标准**：四路 J/B/Fc 量级一致、收敛平稳、不长期贴限幅；抬轮和轻载工况可复现。

---

## 9. 阶段 8：原地逐频辨识等效偏航惯量

### 9.1 当前状态

- 整车 RLS 库/宏/输出已删除；只保留功率 RLS 和舵向 RLS。
- `APP_CHASSIS_JZ_ID_ENABLE` 默认 0。置 1 后独占底盘控制和 VOFA；不需要改帧选择，不要同时启用舵向测试或预测角控制。实验使用分频点批量最小二乘，不是 RLS。
- `APP_CHASSIS_YAW_INERTIA` 当前为 0.93 kg·m²。逐频辨识固件旁路普通模式的横摆限幅，沿用试验激励与差分前馈。
- RLS 帧已改为“功率/舵向 RLS + Jz 离线诊断”：
  - CH5 `w_cmd`，CH6 `w_fb`，CH7 `w_imu`，CH8 `w_fwd`；
  - CH9 `Mz_actual`（由反馈轮扭矩 + 实测舵角合成，仅驱动方向力）；
  - CH10 `Mz_cmd`（力控输出），CH11–13 预留。
- `data/7/辨识惯量.csv` 是 OBSERVER 帧，只有 `w_imu/w_fwd`、没有 `Mz`；可用于确认尺度比，不能直接拟合 Jz。干净数据 `w_imu/w_fwd ≈ 1.09`。详见 [data/7/analysis_vs_scale.md](../../data/7/analysis_vs_scale.md)。

### 9.2 采集步骤

1. 确认 IMU/轮速 `w` 尺度（`data/6`、`data/7` 均约 9%）；没有已知角度/已知 Jz 时只能得相对尺度，不能判定绝对谁对。
2. `app_parameter.h` 中设 `APP_CHASSIS_JZ_ID_ENABLE=1u`，重新 build release 并烧录。仅在平整、附着良好且周围无人无障碍的场地落地测试，保证急停可用，保持载荷和云台状态一致。辨识固件忽略摇杆平动和旋转指令，**用 STOP 停止**。
3. 开始录制 67 通道 VOFA，先保持 STOP，确认 CH20、CH29 均为 1，再使能。上电直接非 STOP 不启动。先以纯旋转切向对舵，驱动轮零力矩；等待至少 1 s 且连续 0.5 s 静止对准（舵误差 <2°），5 s 未就绪则退出。
4. 自动运行一次，正常约 57.3 s（激励 53.3 s、对舵至少 1 s、三次静止各至少 1 s）。500 Hz 角速度内环，平动给定和分配器 Fx/Fy 都为 0，固定切向舵角，正负转靠驱动轮换向。最大请求力矩 4 N·m，单轮轮侧力矩超过 0.30 N·m 则中止。低速不保证无滑移或无漂移，看到异常立即 STOP。
5. 等 CH1=4 或 5 后再录 2 s，切 STOP、保存 CSV。完成或中止后轮向输出清零，不自动循环，不会恢复遥控驾驶；再跑须重新 STOP→使能。实验后改回 `0u` 并重新编译烧录普通固件。

### 9.3 波形与估计量

仿照 Axis Lite 的逐频单音扫频，而不是同时叠加。`lib/lib_chassis_jz_id.c` 的 `sweep` 定义起始频率、频率步长、首末幅值、各频点总周期数 `cycles` 和间隔。每段给定 `ω=A·sin(2πft)`，首周期不参与拟合，整周期过零结束，间隔至少 1 s 且重新静止才切频。单次理论位置跨度为 `A/(πf)`，增加周期提高重复性，并不扩大单次扫角。保持峰值低于保护门限。

| 频率 Hz | 幅值 rad/s | 峰值角加速度 rad/s² | 时长 s | 总周期数 | 拟合周期数 |
|---:|---:|---:|---:|---:|---:|
| 0.25 | 0.80 | 1.26 | 24.00 | 6 | 5 |
| 0.50 | 0.70 | 2.20 | 16.00 | 8 | 7 |
| 0.75 | 0.60 | 2.83 | 13.33 | 10 | 9 |

500 Hz 取扣偏机体系陀螺 z 及实测驱动电流，不使用指令加速度或分配器力矩作为真实响应。驱动力矩估算为 `Σ (x·sinθ − y·cosθ)·Kt·I·gear/R`，电流已校正轮向。每段跳过首周期，剔除过零和 `|ω|<0.06 rad/s`，以约 50 ms 同向非重叠窗口梯形积分，逐频点拟合：

`平均 Mz = J_eff·Δω/Δt + B·平均 ω + Fc·sign(ω) + M0`。

各段至少 40 个窗口，力矩方差 >0.01 (N·m)²，回归非退化，J 为正、R²≥0.75，各段 J 偏离三段平均值不超过 25%，全部通过才置 CH3=1。CH4 是三个频点的算术均值，**只有 CH1=4 且 CH3=1 才可作为候选值**。电流等效惯量包含轮系及转子折算惯量，受 Kt、传动损耗、有效轮径、时间同步、云台反作用影响，不是独立测得的刚体 Jz。先复查各频点和多次实验，核对 CAD/已知附加惯量；不自动写回 `APP_CHASSIS_YAW_INERTIA`。

### 9.4 辨识专用 VOFA（250 Hz）

| 通道 | 值 |
|---|---|
| 1–4 | 阶段（0 等待、1 对舵、2 激励、3 静止间隔、4 完成、5 中止）、故障码、有效位、平均 J（kg·m²） |
| 5–8 | 角速度指令、控制反馈、独立 IMU、轮速正解（rad/s） |
| 9–12 | 电流折算 Mz、限幅后请求 Mz（N·m）、频率 Hz、当前阶段时间 s |
| 13–16 | 平动速率 m/s、最大舵误差 rad、最大纯旋转轮速残差 m/s、当前段窗口数 |
| 17–20 | 最近拟合的 B、Fc、M0、已收到在线 STOP 等待使能 |
| 21–23、24–26 | 各频点 J、各频点 R²，均按频率升序 |
| 27–30 | vx、vy、观测有效、底盘使能 |
| 31–34、35–38、39–42、43–46 | 实测舵角 rad、轮侧角速度 rad/s、反馈电流 A、轮侧命令力矩 N·m（LF/LB/RB/RF） |
| 67 | 发送帧序号 |

CH2：0 正常，1 失能/链路或 yaw 无效，2 反馈异常，3 对舵超时或偏差过大，4 运动越界/跟踪失败/未停稳，5 疑似滑移，6 分配/输出异常，7 任务周期异常，8 拟合未通过（继续记录其余频点）。运动期间舵误差 >5°、平动 >0.12 m/s、陀螺绝对值 >1.15 rad/s、角速度跟踪误差 >0.35 rad/s 持续 0.2 s，或任意轮的纯旋转速度残差最大值 >0.08 m/s 持续 40 ms 时中止。该残差也可能来自平移或轮径误差，不是打滑真值。

**通过标准**：Jz 在物理合理范围、不同时间段稳定；尺度经独立参考确认；填完 `APP_CHASSIS_YAW_INERTIA` 后复测力控。

---

## 10. 阶段 9：分配器 μ、质心高度、SOCP 接入

- `APP_CHASSIS_ALLOC_MU=1.5`：轮胎附着摩擦圆，不是整车广义摩擦模型；整车广义摩擦参数已删除。需要滑移/轮力/称重数据，当前没有可靠传感器，建议保持手动值或做专门滑移试验。
- `CHASSIS_CG_HEIGHT=0.20`：当前无称重，靠 IMU+电机不可可靠辨识；可用四秤+倾斜法/机械量，或保持名义值。
- `APP_CHASSIS_ALLOC_LOAD_TRANSFER=1` 时，静态轮载叠加纵横向载荷转移，截断负值并恢复总载荷，置信度不参与摩擦圆计算。检查 CH8～11、CH40～41 与 CH43～46。SOCP_CHECK 帧的 CH68～71 为轮向外力估计，CH72 为其有效掩码。CH73～76 记录各轮投影速度。按 CH78、77、66、32 顺序还原四拍求解状态。CH79 为上一拍整拍耗时（µs），CH80 为累计超时拍数。CH81～84 为可输出度，CH85～88 为滤波超速量，CH89～92 为最终权重，CH93 为两版可输出度共用的有效掩码。CH94～97 为控制用可输出度，CH98～101 为滤波绝对速度残差，CH102 为两轮一致性系数。CH103～104 记录固定缩放因子后的重分配状态和迭代数。CH105～108 是未衰减的原始轮端前馈，CH109 是统一前馈比例，CH110 是当拍求解与选用总耗时（µs）。CH111～114 为高速空转风险 S2（含驱动方向门控），CH115～118 是有效半径 μN·max(q, 0.05)（N）。
- 先架空核对方向和 STOP，再低速验证。未收敛或拒绝输出时发零轮矩，不回退到最小范数。详见 [SOCP 实车验证](SOCP力分配模型、数据来源与实车验证.md)。

---

## 11. 脚本和命令速查

### 11.1 主机端自检（换车先跑）

```bash
cd betarobot_all_rudder_chassis

python3 BetaRobot/lib/lib_chassis/tools/verify_kinematics.py \
  --half-len 0.1535 --half-width 0.1535 --radius 0.05025

./lib/tools/test_chassis_torque_alloc.sh
./appdrvlib/tools/test_chassis_eskf.sh /tmp/chassis_eskf_sim
```

### 11.2 IMU

```bash
# 需要临时：APP_IMU_VOFA_ENABLE=1, APP_IMU_VOFA_BASE_CH=68, VOFA_CHANNELS=86
python3 betarobot_all_rudder_chassis/BetaRobot/lib/lib_imu_preproc/tools/bmi088_calib.py \
  data/<批次>/imu_static.csv --base 68 --skip 20 --tail 60

python3 betarobot_all_rudder_chassis/BetaRobot/lib/lib_imu_preproc/tools/bmi088_mount_calib.py \
  data/<批次>/imu_static.csv --base 68 --skip 5
```

### 11.3 观测器/ESKF

```bash
python3 betarobot_all_rudder_chassis/appdrvlib/tools/analyze_chassis_eskf.py \
  data/<批次>/observer.csv --mass <质量kg> --out data/<批次>/analysis_eskf

python3 betarobot_all_rudder_chassis/appdrvlib/tools/analyze_chassis_attitude.py \
  data/<批次>/observer.csv --out data/<批次>/analysis_att
```

### 11.4 RLS

```bash
cd data/<批次>
# 文件名/路径按脚本当前实现：同目录 vofa+.csv
cp ../4/analyze_power_rls.py .
cp ../4/analyze_rls.py .
python3 analyze_power_rls.py
python3 analyze_rls.py
```

- `analyze_power_rls.py`：功率单路，适合当前 `POWER=1, CHASSIS=0, STEER=0`。
- `analyze_rls.py`：要求三路计数/valid 一致；只在三路 RLS 同时开启或改造脚本后使用。

### 11.5 力控/yaw/舵向

- 力控/yaw：当前没有可直接服用的通用脚本；CONTROL 帧的 yaw/w/分配分析可复制 `data/3/analysis_after_force_limit/analyze_yaw.py` 到新批次目录，按当前 67ch 帧核对通道；脚本中的 PID 身份检查（yaw P=2、w P=20）要随增益修改。
- 舵向三级 PID：用 STEER 帧 + `appdrvlib/tools/analyze_chassis_steer.py`；自动激励宏见 5.1。旧的半舵脚本不适用。

---

## 12. 新车 bring-up 检查清单（可直接照做）

### A. 机械/安全

- [ ] 轮子/舵机安装、转向零位、轮向方向、CAN ID 与总线负载
- [ ] 电池/超级电容/急停/限幅；架空时先确认轮子转向正确
- [ ] 读一遍 `robot_def.h` 的几何/减速比/质量/零位/方向
- [ ] 确认任一模块掉线每秒单响，额外功率开启时双音提示一次，CH30 随档位切换为 70 或 170 W

### B. 测量

- [ ] 四轮静态载荷称重，填 `APP_CHASSIS_MASS_*`，核对总质量
- [ ] 轮半径/半轴距/半轮距/减速比/扭矩常数复核
- [ ] `CHASSIS_CG_HEIGHT` 机械量/四秤法（没有条件就标记 TODO）

### C. IMU/观测器

- [ ] 陀螺零偏（静止 5 min）；需要温漂时 30~60 min 自热
- [ ] 安装矩阵 roll/pitch 复核，yaw 机械核对
- [ ] 杆臂：SW 机械值 x=0.049623,y=0.133199,z=0；z 高度待实测
- [ ] 陀螺 z / 轮速正解 w 尺度核对（历史 7%，data/6 约 9%）
- [ ] ESKF 静态+动态数据，`analyze_chassis_eskf.py` 无发散/持续低置信
- [ ] 恢复 `APP_IMU_VOFA_ENABLE=0`、VOFA 通道配置

### D. 运动学/舵向

- [ ] `verify_kinematics.py`、`test_chassis_torque_alloc.sh`、`test_chassis_eskf.sh` 通过
- [ ] 架空核对舵零位/方向/theta/vx vy w 符号
- [ ] 抬轮调舵向：电流 → 速度 → 角度；4 舵一致
- [ ] 使用 STEER 帧 + `APP_STEER_TEST_ENABLE`，检查 4 舵目标/实际/三级输出/误差
- [ ] 舵角预测 `APP_STEER_PREDICT_DELAY_S` 用阶跃数据复核

### E. 力控

- [ ] 质量/坡度前馈符号；`FF_*` 滤波器；惯量前馈先留 0；整车摩擦前馈已移除
- [ ] w 内环（隔离 yaw 外环、vx/vy=0）
- [ ] yaw 角度外环（theta 阶跃）
- [ ] vx/vy 矢量速度环（FREE、w=0、多方向）
- [ ] 回归：直线/加减速/左右转/旋转/斜行；检查饱和/CPU

### F. RLS

- [ ] 功率 RLS：静止标定 k3 → 多工况激励 → `analyze_power_rls.py` 残差/收敛
- [ ] 舵向 RLS：抬轮、平滑方向扫描，四路 J/B/Fc 一致
- [ ] 整车 Jz：确认 w 尺度，逐频旋转，检查专用帧 CH1~4、CH21~26
- [ ] 验证后的参数再手工写回 `robot_def.h` / `app_parameter.h`，不要直接信 `valid=1`

### G. 收尾

- [ ] 恢复 `APP_CHASSIS_VOFA_FRAME_SELECT` 到需要的帧；恢复限幅
- [ ] 更新 `parameter_source_table.md` / `.csv` 的值和来源
- [ ] 把原始数据、脚本输出、README（commit/参数/工况）归档

---

## 13. 已知坑和注意事项

1. **帧选错**：当前默认 `TASK`（任务耗时/栈诊断），看不到控制/观测器/RLS/舵向；每次测试前确认 `APP_CHASSIS_VOFA_FRAME_SELECT`，采完切回需要的帧。
2. **IMU 标定块与 67ch 帧重叠**：启用时把 `APP_IMU_VOFA_BASE_CH` 移到 68，`VOFA_CHANNELS` 加到 86，并选 CONTROL/OBSERVER；不要用 RLS 帧（会清零 68~86）。
3. **杆臂脚本是旧 25ch 布局**：当前代码保留的 `ChassisVofaImuMountCalibSend` 是 25ch；不要直接对 67ch 帧用旧通道索引。
4. **RLS `valid` 不是质量认证**：当前没有激励/条件数门控；历史数据出现过质量不一致、B 贴上限、四路舵向 B 相差 22 倍。
5. **RLS 不写回控制**：功率/舵向 RLS 输出目前只上 VOFA；改 `APP_RLS_*` 不会改变当前 PID。真正影响控制的是手动填写的 `APP_CHASSIS_YAW_INERTIA`、`APP_CHASSIS_MASS_*`、`APP_CHASSIS_FF_*`。整车 RLS 和 `APP_CHASSIS_FRIC_*` 已删除。
6. **功率 RLS 只含 4 轮向**：不要把舵向电流/速度加进模型；`chassis_power_w` 不含舵向功率。
7. **功率 RLS 的 Kt/k1/k2 可能共线**：当前代码三参数同时拟合；没有“固定 Kt”开关。先看残差和限幅，不要用大激励硬压。
8. **SOCP 的侧向力不是独立执行器**：只把滚动方向的轮端力矩发给驱动电机，过渡段要检查侧向力贡献。
9. **区分两层限幅**：电机和附着能力共同限制期望广义力；SOCP 按摩擦圆、`APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N` 和功率预算分配。
10. **舵向三级环在 STEER 帧，vx/vy 模长 PID 没有 VOFA 通道**：舵向调参用 STEER 帧；vx/vy 模长 PID 仍用 Live Watch（`s_chassis_force_ctrl.data`）或 CONTROL 帧的输入/前馈推算。当前 CONTROL 帧的 yaw/w PID 通道只覆盖 w 和 yaw 外环。
11. **当前 `vx/vy` 是模长单 PID**：不要按旧经验分别调 x/y；方向一致性/多方向幅值对称性比单轴阶跃更重要。
12. **改变 RLS 初值会同时改变归一化尺度**：功率 RLS 的 `APP_RLS_POWER_*_INIT` 与 `*_SCALE` 当前是别名；改一个必须同步检查另一个和 `PARAM_MIN/MAX`。
13. **上电静态标定**：功率 RLS 的 `k3` 标定要求上电/静止满足 `STATIC_CAL_*` 条件；车一动就重新计数，标定未完成时功率 RLS 不更新。
14. **轮胎/地面**：舵向 RLS 要抬轮；整车/功率 RLS 要避免打滑和拖滑；地面材质/温度会影响摩擦参数，换场地要重验。
15. **参数版本**：一次只改一组；修改后重新编译、记录 commit 和完整参数；调完更新参数表。

---

## 14. 建议的下一批数据（按优先级）

1. **IMU 零偏/温漂 + 安装角**：按 3.1/3.2 的临时配置，静止 5~60 min。
2. **观测器动态**：OBSERVER 帧，直线/转向/原地旋转/加减速；先解决轮速/陀螺尺度问题（data/6 约 9%）。
3. **舵向三级环**：抬起车，`STEER` 帧 + `APP_STEER_TEST_ENABLE=1`，小角度方波/正弦；建议轮向 0 力矩（地面带载测试可设 0）。
4. **力控**：CONTROL 帧，FREE 模式 vx/vy 多方向阶跃、w 阶跃、yaw theta 阶跃；逐步降低限幅做回归。
5. **功率 RLS**：RLS 帧，静止 + 直线/转向/旋转多工况；先固定 `k3`，再看 `Kt/k1/k2`。
6. **舵向 RLS**：抬轮、平滑激励；四路一致性通过后再考虑接入预测。
7. **整车 Jz**：按第 9 节执行逐频辨识。
