# 全舵底盘

本仓库是应用根目录，`BetaRobot/` 是框架子模块。使用 CMake ≥ 3.25、Ninja 和支持 C23 的 Arm GNU Toolchain。

```bash
git submodule update --init BetaRobot
cmake --preset default
cmake --build --preset Debug
cmake --build --preset Release
```

固件位于 `build/{Debug,Release}/<应用根目录名>.elf`，同目录生成 BIN、HEX、MAP 和 LST。用 VS Code 打开应用根目录，Launch 和 Attach 按目录名选择固件。若移动或重命名目录，先清理旧构建缓存再配置。

- `CMakeLists.txt`：模块依赖、编译选项和 JSF AV 规则。板型和内置 CubeMX 工程均为 `DM_MC02`，可分别设置 `BETAROBOT_HAL_DIR` 和 `BETAROBOT_BSP_MAP_DIR` 覆盖 CubeMX 与外设映射，详见 [框架说明](BetaRobot/readme.md)。
- `robot_def.h`：硬件、几何、安装方向和电机零位。`app_parameter.h`：任务频率、控制参数、分配器和遥测帧选择。`app_rls_parameter.h`：辨识参数。
- `app/app_vofa_cfg.h` 配置 UART10。普通控制默认发送 `SOCP_CHECK` 帧，118 个用户通道（CH89～92 为最终权重，CH94～97 为控制用可输出度，CH103～110 为重分配与前馈诊断，CH111～114 为高速空转风险 S2（含驱动方向门控），CH115～118 为有效摩擦圆半径），500 Hz 控制任务每四拍发送一次。

默认使用普通控制。仅在车架固定、四轮离地时将 `app_parameter.h` 中的 `APP_CHASSIS_WHEEL_ID_ENABLE` 改为 1，重新编译烧录。使能后四轮自动正反转，落地前改回 0 并重新烧录。详见 [四轮架空辨识](docs/四轮架空辨识.md)。

主机自检使用 GCC，不需要连接开发板：

```bash
bash lib/tools/test_chassis_eskf.sh
bash lib/tools/test_chassis_torque_alloc.sh
bash BetaRobot/lib/lib_chassis_torque_alloc/tools/test_instances.sh
bash BetaRobot/lib/lib_motor_dynamics/tools/test_motor_dynamics.sh
bash BetaRobot/lib/lib_motor_power/tools/test_motor_power.sh
bash lib/tools/test_mu_id.sh
bash lib/tools/test_wheel_id.sh  # 需要 Python 3 和 NumPy
```
