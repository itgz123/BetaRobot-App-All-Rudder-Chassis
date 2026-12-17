# appdrvlib_chassis_eskf（all_rudder IMU + ESKF 封装层）

> 通用 6+n 维 ESKF 核心在
> [`lib/lib_chassis_eskf`](../../../lib/lib_chassis_eskf/README.md)。
> 本目录现在把 **drv_bmi088 + lib_imu_preproc + 6 状态 IMU ESKF + 6+n 底盘 ESKF**
> 全部封装；app_chassis 只调用 `AppDrvLibChassisEskfInit/UpdateWithImu/GetData`。
> 参数全部在 `app_parameter.h` / `robot_def.h`；控制反馈按
> `APP_CHASSIS_CONTROL_OBS_SOURCE` 选择独立观测或融合观测。4 个称重实测的
> `Fn_static` 由适配层透传，`Fn_dynamic = Fn_static × conf` 由通用 lib 计算。

## 目录

```
app/all_rudder_chassis/appdrvlib/
  appdrvlib_chassis_eskf.c/.h   BMI088+preproc+IMU ESKF+6+n ESKF 封装 + Fn 透传
  tools/
    test_chassis_eskf.c/.sh     主机端仿真 + 自检（4 舵轮、轮速尺度变体）
    test_chassis_eskf_attitude.c 静置倾角收敛（验证重力 H/注入符号）
    analyze_chassis_eskf.py     64ch VOFA 数据分析 + 报告/图
    analyze_chassis_attitude.py 陀螺积分参考的姿态对比
```

## 本层做什么 / 不做什么

做：

- 初始化/每拍更新 BMI088 驱动、`lib_imu_preproc`、6 状态 IMU 姿态 ESKF 和 6+n 融合
  ESKF（所有配置从 `app_parameter.h` / `robot_def.h` 宏取）；
- 把 app 的 4 舵轮几何（LF/LB/RB/RF，矩形四角）装成 `LibChassisConfig_s`；
- app 只传 4 轮反馈、独立 B4 正解、4 个 Fn_static（当前 = 标称质量 × g）；IMU 由本层内部提供；
- 输出两套观测量：A 融合 (`quat/euler/vx/vy/w/conf/...`) 与 B 独立
  (`imu_euler/imu_yaw_rate*`、`fwd_vx/vy/w`)；
- 按 `APP_CHASSIS_CONTROL_OBS_SOURCE` 选出控制反馈：
  `control_pitch/roll/w/vx/vy`、`control_att_valid/control_vel_valid`；
- `fn_dynamic = fn_static × conf` 由通用 lib 直接计算；
- 保留 `fwd_est_vx/vy/w/fwd_est_valid`（通用库有效轮正解，门控/诊断）以及原输出字段。

不做：

- 不含通用 6+n 观测器算法细节（见 `lib_chassis_eskf` README）；
- 不含法向力/支持力计算模型（不做 WFC/载荷转移）；Fn_static 由 app 传入（当前为标称质量 × g，未来可用实测称重）；
- 不驱动电机、不读云台 CAN、不改控制；IMU 的 BMI088 SPI 由内部 `drv_bmi088` 完成；
- 独立观测目前仍复用 `drvlib_bmi088_kalman_eskf`（内部 6 状态姿态 ESKF），未来换成
  通用 6 轴 IMU 姿态 lib 时只需替换本层内部实现，app_chassis 接口不变。

## 与原 10 维实现的对应

算法/状态/量测/置信度/门控已整体搬到 `lib_chassis_eskf`，本层只做映射。原 10 维
（n=4）的误差索引与通用库一致：

| 索引 | 误差 | 输出 |
| --- | --- | --- |
| 0..2 | δθ | roll/pitch/yaw |
| 3..4 | δvx/δvy | vx/vy |
| 5 | δw | w（yaw_v） |
| 6..9 | δc[LF/LB/RB/RF] | 4 轮置信度（无效轮输出 0） |

`APP_DRVLIB_CHASSIS_ESKF_INSTANCE_DEF(name)` 内部是
`ESKF_INSTANCE_DEF(name_eskf, 10, 16, 0)` + `name.lib.eskf = &name_eskf`。
`AppDrvLibChassisEskfInit` 先初始化内部 BMI088→预处理→IMU ESKF，再把宏配置映射到
`LibChassisEskfConfig_s` 并调用 `LibChassisEskfInit`。app_chassis 传 `NULL`，全部使用
`app_parameter.h` / `robot_def.h` 的参数。

支持力链路：`Fn_static` 由 app 传入（`AppDrvLibChassisEskfInput_s.fn_static[4]` +
`fn_static_valid`），适配层透传给 `lib_chassis_eskf`，由 lib 直接算
`Fn_dynamic = Fn_static × conf`。当前仓库没有称重传感器，app_chassis 用 4 轮标称质量 × g
计算 Fn_static 并置 `valid=1`；以后接入称重时，替换 app_chassis 里这 4 个值即可，
WFC/法向力模型不再参与。

## 控制源选择

`app_parameter.h` 中：

```c
#define APP_CHASSIS_CONTROL_OBS_INDEPENDENT 0u
#define APP_CHASSIS_CONTROL_OBS_FUSED       1u
#define APP_CHASSIS_CONTROL_OBS_SOURCE APP_CHASSIS_CONTROL_OBS_INDEPENDENT
```

- `INDEPENDENT`：控制用 BMI088 6 状态 IMU ESKF 的姿态/陀螺 z + 轮速 B4 正解 vx/vy；
- `FUSED`：控制用 `lib_chassis_eskf` 的 6+n 融合结果（姿态/速度/w）；
- 两套观测都在每拍计算，VOFA 仍同时输出 A/B；只切换控制反馈。
- app_chassis 不读该宏；appdrvlib 把选中结果放在
  `control_pitch/roll/w/vx/vy`、`control_att_valid/control_vel_valid`。

## 调试观察（文件 static）

`appdrvlib_chassis_eskf.c` 把内部关键中间量保留为文件 static，Live Watch 可直接看：

| 变量 | 内容 |
| --- | --- |
| `s_dbg_imu` | BMI088 6 状态 IMU ESKF 完整输出（q/euler/gyro/acc/bias/valid/tilt/r_inflate/...） |
| `s_dbg_preproc` | 实际喂给 6+n 融合 ESKF 的 `LibImuPreproc_Output_s` |
| `s_dbg_chassis_state` | 4 轮输入：舵角 + 轮侧角速度 |
| `s_dbg_wheel_valid` | 4 轮有效位 |
| `s_dbg_lib_in` | 6+n 融合 ESKF 完整输入结构（指向上面三个 + Fn） |
| `s_dbg_lib_out` | 6+n 融合 ESKF 原始输出（conf/残差/P/门控/支持力/...） |
| `s_dbg_app_in` | 高层输入：app 的轮子/正解/Fn + 内部 IMU 覆盖 |

另有 `s_bmi088_imu` / `s_bmi088_eskf` 两个文件 static 实例，可直接看驱动数据和 6 状态滤波器内部状态。
控制源选择结果仍在 `g_chassis_eskf.data.control_*` 和 VOFA flags bit12~14 中；这些 `s_dbg_*`
只是调试快照，不参与对外接口。主机测试（`-DAPP_DRVLIB_CHASSIS_ESKF_HOST_TEST`）只定义通用
链路的那几个 `s_dbg_*`，不定义 `s_dbg_imu` / `s_dbg_app_in`。

## 主机测试

```bash
cd app/all_rudder_chassis/appdrvlib/tools
./test_chassis_eskf.sh /tmp/chassis_eskf_sim
```

主机测试用 `-DAPP_DRVLIB_CHASSIS_ESKF_HOST_TEST` 跳过 BMI088/app 板级头，只测试
IMU 输入的低层适配路径；固件路径由整体编译验证。

当前结果（2026-12-16，适配层走 lib_chassis_eskf）：

- 4 舵轮真值轨迹：全段 A(ESKF) vx/vy/w RMS 0.0075/0.0004/0.0084，
  B 的 vx/vy 用有效轮正解、w 用 gyro z：0.0500/0.0004/0.0060；打滑段
  A 0.0140/0.0003/0.0020，B 0.1500/0.0005/0.0060；LF 置信度最低 0.061；
  （若 B 的 w 也取有效轮正解，见通用 lib README 的 0.1628/0.4885）
- 静置倾角收敛 PASS；
- 通用 lib 自己的测试（4 全向/4 麦轮/3 全向/8 舵轮/无效 LF）见
  `lib/lib_chassis_eskf/tools/test_chassis_eskf.sh`。

## 数据 / 历史结论

- `data/2` 修复 CAN 后的分析见 [data/2/README.md](../../../../data/2/README.md)；
  上一轮 LF 反馈缺失的分析归档在 `data/2/before_canfix/`。
- 修复后全四轮 `w_imu on w_fwd` turn 斜率约 1.020（旧 data/2 的 1.066 是 LF 缺失/
  三舵轮重建偏差）；A 的 roll/pitch 高频在门控启用后优于 drvlib B。
- 本适配层对无效轮输出 `conf=0`，所以 `Fn_dynamic=Fn_static×conf` 自动为 0；
  `Fn_static` 当前是“轮上标称质量 × g”的支持力输入，不再是 WFC 模型；未来可替换为
  实测称重。`data/2` 里的支持力是旧 WFC 模型的历史结果；新采集数据将显示当前输入及其动态值。

## 下一步 / 已知限制

1. 独立 IMU 观测内部仍使用 `drvlib_bmi088_kalman_eskf`；未来通用 6 轴姿态 lib 完成后
   只替换本层内部实现，app_chassis 仍只调用本层；
2. `Fn_static` 当前由 app_chassis 用 4 轮标称质量 × g 计算；要实测/标定 CG、载荷转移时再接入 4 路称重；
3. 无效轮的内部 c 仍按过程恢复，输出 conf=0；恢复有效后内部 c 连续；
4. 通用 lib 的 `n_rudder/n` 由 `LibChassisConfig_s` 决定；本适配层固定 4 舵轮；
5. 陀螺零偏仍用 `lib_imu_preproc` 离线标定，不在观测器状态里；
6. 本层与通用 lib 的关系、量测布局、轮型支持详见
   [`lib/lib_chassis_eskf/README.md`](../../../lib/lib_chassis_eskf/README.md)。
