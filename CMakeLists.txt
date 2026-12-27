# 应用根目录名同时作为工程名、固件目标名和输出文件名，与 VS Code 的 workspaceFolderBasename 一致。
cmake_minimum_required(VERSION 3.25)
cmake_path(GET CMAKE_CURRENT_SOURCE_DIR FILENAME APP_NAME)
project("${APP_NAME}" LANGUAGES C CXX ASM)

add_subdirectory(BetaRobot)
add_executable(${PROJECT_NAME})

# 应用源码。分配器计算和输出选择由 app_parameter.h 控制，不在 CMake 中解析头文件。
target_sources(${PROJECT_NAME} PRIVATE
    app/app.c                                 # 初始化、周期任务与运行统计
    app_chassis/app_chassis.c                 # 底盘控制、云台通信与遥测
    app_chassis/wheel_id.c                    # 单轮架空辨识，由 app_parameter.h 开关控制
    app_chassis/mu_id.c                       # 顶墙动摩擦辨识
    appdrvlib/appdrvlib_chassis_eskf.c         # IMU 与轮速融合观测
    appdrvlib/appdrvlib_chassis_force_ctrl.c   # 速度指令到车体广义力的闭环控制
    appdrvlib/appdrvlib_chassis_torque_alloc.c # 最小范数与 SOCP 分配器适配
    lib/lib_chassis_torque_alloc.c             # 底盘 SOCP 模型，调用框架的通用 IPM
    lib/lib_chassis_jz_id.c                    # 绕 Z 轴转动惯量辨识
    lib/lib_rls_power.c                        # 功率模型参数辨识
    lib/lib_rls_steer.c                        # 舵向模型参数辨识
)

# 应用头文件搜索路径，仅供本固件目标使用。
target_include_directories(${PROJECT_NAME} PRIVATE
    .           # 硬件定义、控制与 RLS 参数
    app         # 任务接口、跨板消息和 VOFA 配置
    app_chassis # 底盘任务接口
    appdrvlib   # 观测、力控和分配器适配层
    lib         # 底盘专用算法；通用库由 BetaRobot 添加
)

# 板型决定 CPU/FPU、启动代码、链接脚本和调试配置，可选 DM_MC02、DJI_A、DJI_C。
set(BETAROBOT_BOARD DM_MC02 CACHE STRING "Board profile")
# 内置 CubeMX 工程对应 BetaRobot/cubemx/<名称>，独立于板型，留空时跟随板型。
set(BETAROBOT_HAL_CONFIG DM_MC02 CACHE STRING "Built-in CubeMX project")
# 非空时优先使用应用自带的 CubeMX 工程根目录，须包含 cmake/stm32cubemx/CMakeLists.txt。
set(BETAROBOT_HAL_DIR "" CACHE PATH "Application CubeMX directory")
# 自定义 bsp_map.c 和 bsp_map.h 所在目录。留空按板型选择，不自动跟随 CubeMX 工程。
set(BETAROBOT_BSP_MAP_DIR "" CACHE PATH "Application bsp_map.c/.h directory")

# 声明应用使用的模块，框架递归补齐依赖、添加源码并设置对应的 _USED 宏。
betarobot_use(
    BSP_APP                   # 周期任务、耗时监测与超时上报
    BSP_FREERTOS_STATUS       # FreeRTOS 任务状态、栈余量与 CPU 占用
    BSP_CAN_LIST_LUT          # CAN 接收 ID 查表加速
    BSP_LOG                   # 板端日志

    LIB_MATH_TRIG_LUT         # 三角函数查表，表类型和精度见下方
    LIB_CRC_TABLES            # CRC 校验查找表
    LIB_FSM_TABLE             # 表驱动状态机
    LIB_MAHONY                # Mahony 姿态解算
    LIB_IMU_ESKF              # IMU 预处理与姿态估计
    LIB_RLS                   # 递推最小二乘辨识
    LIB_CHASSIS_ALL_RUDDER    # 四舵轮几何配置和底盘运动学
    LIB_CHASSIS_ESKF          # 底盘融合观测器
    LIB_IPM                   # SOCP 力分配使用的原对偶内点法
    LIB_AXIS_PID_LITE         # 单轮辨识位置、速度串级 PID 与正弦激励
    LIB_TRAJ                  # 单轮辨识限 jerk 往返轨迹
    LIB_MOTOR                 # 电机反馈处理和三级级联 PID

    DRV_BMI088                # BMI088 数据采集
    DRV_DBUS                  # DBUS 遥控协议
    DRV_SBUS                  # SBUS 遥控协议
    DRV_DJIMOTOR_BROADCAST    # DJI 舵向和轮向电机分组收发
    DRV_DMMOTOR               # 云台 Yaw 电机反馈
    DRV_LKMOTOR_BROADCAST     # LK 电机分组收发
    DRV_BUZZER                # 蜂鸣器提示音
    DRV_SUPER_CAP_YQ2027      # 超级电容通信
    DRV_COMM                  # 云台与底盘之间的通信协议
    VOFA                      # VOFA+ JustFloat 串口遥测
)

# 应用和驱动共用同一份串口与通道配置；三角函数查表的两项参数需同时设置。
target_compile_definitions(${PROJECT_NAME} PRIVATE
    VOFA_CONFIG_HEADER="app_vofa_cfg.h"
    LIB_MATH_TRIG_LUT_SPEED=1 # 0：四分之一周期表；1：全周期表
    LIB_MATH_TRIG_LUT_PREC=3  # 0～3 精度递增，当前全周期表约占 32 KiB Flash
)

# 生成 ELF、MAP、BIN、HEX；DISASSEMBLY 追加反汇编 LST，READELF 追加 ELF 分析报告。
betarobot_firmware(${PROJECT_NAME} DISASSEMBLY READELF)

# ALL 启用框架支持的全部 JSF AV 规则，也可替换为以下选项的组合：
# WARNINGS / WERROR：自有代码加强告警 / 告警视为错误；STACK_PROTECTOR / STACK_USAGE：栈保护 / 栈用量报告。
# NO_HEAP：检查堆分配符号（仅告警）；NO_EXCEPTIONS / NO_RTTI：禁用 C++ 异常 / 运行时类型信息。
betarobot_jsf_av(${PROJECT_NAME} ALL)
