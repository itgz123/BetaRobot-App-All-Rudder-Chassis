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
- `app/app_vofa_cfg.h`：应用和驱动共用的 UART10 与 67 个用户通道。默认 `SOCP_CHECK` 帧，500 Hz 控制任务每两拍发送一次。

架空标定 M3508 的轮端惯量和双向摩擦时，把 `app_parameter.h` 中的 `APP_CHASSIS_WHEEL_ID_ENABLE` 改为 1，按原流程编译烧录。详见 [单轮架空辨识](docs/单轮架空辨识.md)。

主机自检使用 GCC，不需要连接开发板：

```bash
bash appdrvlib/tools/test_chassis_eskf.sh
bash lib/tools/test_chassis_torque_alloc.sh
```
